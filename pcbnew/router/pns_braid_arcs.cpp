/*
 * This program source code file is part of KiCad, a free EDA CAD application.
 *
 * Copyright The KiCad Developers, see AUTHORS.txt for contributors.
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation; either version 2
 * of the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#include "pns_braid_arcs.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <mutex>
#include <unordered_map>

#include <geometry/shape_arc.h>
#include <math/util.h>

namespace PNS {

namespace BRAID_ARCS
{

namespace
{

/// A curve is halved at most this many times; what is left is a segment.
constexpr int MAX_DEPTH = 16;

/// Samples of a curve checked against each biarc between its ends.
constexpr int SAMPLES = 16;

/// The step the tangents of a curve are worked out with (IU).
constexpr double TANGENT_STEP = 100.0;

/// A chord this many times longer than its neighbour is a straight: the tangent where they
/// meet is its direction.
constexpr double STRAIGHT_RATIO = 12.0;

/// One arc standing for chords arrives within this of their curve's way there (radians).
constexpr double SINGLE_TURN = M_PI / 180.0;

/// A chord kept as it is where nothing fits turns off the copper's way at most this (radians).
constexpr double CHORD_TURN = M_PI / 720.0;

/// A joint this near the line through its neighbours is dropped from a straight (IU).
constexpr double COLLINEAR = 1.0;

/// How much tighter than the least radius a fitted arc may be (a fraction): rounding's slack.
constexpr double RADIUS_SLACK = 0.02;


double cross( const VECTOR2D& aA, const VECTOR2D& aB )
{
    return aA.x * aB.y - aA.y * aB.x;
}


VECTOR2D unit( const VECTOR2D& aV )
{
    const double n = aV.EuclideanNorm();
    return n > 0.0 ? aV / n : VECTOR2D( 1.0, 0.0 );
}


VECTOR2D leftOf( const VECTOR2D& aT )
{
    return VECTOR2D( -aT.y, aT.x );
}


VECTOR2D rotate( const VECTOR2D& aV, double aAngle )
{
    const double c = std::cos( aAngle );
    const double s = std::sin( aAngle );
    return VECTOR2D( aV.x * c - aV.y * s, aV.x * s + aV.y * c );
}


VECTOR2I grid( const VECTOR2D& aP )
{
    return VECTOR2I( KiROUND( aP.x ), KiROUND( aP.y ) );
}


double segmentDistance( const VECTOR2D& aA, const VECTOR2D& aB, const VECTOR2D& aP )
{
    const VECTOR2D d = aB - aA;
    const double   l2 = d.Dot( d );
    const double   t = l2 > 0.0 ? std::clamp( ( aP - aA ).Dot( d ) / l2, 0.0, 1.0 ) : 0.0;

    return ( aA + d * t - aP ).EuclideanNorm();
}


/// An arc (or a line) from m_a to m_b.
struct PART
{
    VECTOR2D m_a;
    VECTOR2D m_b;
    bool     m_line = true;
    VECTOR2D m_centre;
    double   m_radius = 0.0;
    double   m_sweep = 0.0;   ///< Signed, positive turning left.

    VECTOR2D Mid() const
    {
        return m_line ? ( m_a + m_b ) / 2.0 : m_centre + rotate( m_a - m_centre, m_sweep / 2.0 );
    }

    /// How far its curve bows off its chord.
    double Sagitta() const { return m_line ? 0.0 : m_radius * ( 1.0 - std::cos( m_sweep / 2.0 ) ); }

    double Distance( const VECTOR2D& aP ) const
    {
        if( m_line )
            return segmentDistance( m_a, m_b, aP );

        const VECTOR2D a0 = m_a - m_centre;
        const VECTOR2D v = aP - m_centre;
        const double   angle = std::atan2( cross( a0, v ), a0.Dot( v ) );
        const bool     inside = m_sweep >= 0.0 ? ( angle >= 0.0 && angle <= m_sweep )
                                               : ( angle <= 0.0 && angle >= m_sweep );

        if( inside )
            return std::abs( v.EuclideanNorm() - m_radius );

        return std::min( ( aP - m_a ).EuclideanNorm(), ( aP - m_b ).EuclideanNorm() );
    }
};


/// From aP leaving along unit aT, to aQ: the one arc (or the line) that does it.
PART tangentArc( const VECTOR2D& aP, const VECTOR2D& aT, const VECTOR2D& aQ )
{
    PART part;
    part.m_a = aP;
    part.m_b = aQ;

    const VECTOR2D c = aQ - aP;
    const double   l2 = c.Dot( c );
    const double   cr = cross( aT, c );

    if( l2 <= 0.0 || std::abs( cr ) <= 1e-12 * l2 )
        return part;

    const double k = 2.0 * cr / l2;

    part.m_line = false;
    part.m_radius = 1.0 / std::abs( k );
    part.m_centre = aP + leftOf( aT ) / k;
    part.m_sweep = 2.0 * std::atan2( cr, aT.Dot( c ) );
    return part;
}


struct BIARC
{
    PART m_first;
    PART m_second;
    bool m_ok = false;
    bool m_single = false;   ///< One arc (m_first, m_second the same).

    double Distance( const VECTOR2D& aP ) const
    {
        return std::min( m_first.Distance( aP ), m_second.Distance( aP ) );
    }
};


/// The biarc from aP0 along unit aT0 to aP1 arriving along unit aT1, its two tangent lengths
/// equal.  Not ok when there is none, or it turns back on itself.
BIARC biarc( const VECTOR2D& aP0, const VECTOR2D& aT0, const VECTOR2D& aP1, const VECTOR2D& aT1 )
{
    BIARC          out;
    const VECTOR2D v = aP1 - aP0;
    const VECTOR2D t = aT0 + aT1;
    const double   vv = v.Dot( v );
    const double   vt = v.Dot( t );
    const double   denom = 2.0 * ( 1.0 - aT0.Dot( aT1 ) );
    double         d = 0.0;

    if( vv <= 0.0 )
        return out;

    if( denom < 1e-12 )
    {
        // Parallel tangents: a line when they are along the chord, else an S of two halves
        if( std::abs( cross( aT0, v ) ) <= 1e-9 * vv && v.Dot( aT0 ) > 0.0 )
        {
            out.m_first = tangentArc( aP0, aT0, ( aP0 + aP1 ) / 2.0 );
            out.m_second = tangentArc( ( aP0 + aP1 ) / 2.0, aT0, aP1 );
            out.m_ok = true;
            return out;
        }

        if( v.Dot( aT1 ) <= 0.0 )
            return out;

        d = vv / ( 4.0 * v.Dot( aT1 ) );
    }
    else
    {
        d = ( -vt + std::sqrt( vt * vt + denom * vv ) ) / denom;
    }

    if( !( d > 0.0 ) )
        return out;

    const VECTOR2D j = ( aP0 + aT0 * d + aP1 - aT1 * d ) / 2.0;

    out.m_first = tangentArc( aP0, aT0, j );

    const VECTOR2D mid = out.m_first.m_line ? aT0 : rotate( aT0, out.m_first.m_sweep );

    out.m_second = tangentArc( j, unit( mid ), aP1 );
    out.m_ok = std::abs( out.m_first.m_sweep ) <= M_PI / 2.0
               && std::abs( out.m_second.m_sweep ) <= M_PI / 2.0;
    return out;
}


/// Each part either straight enough to be a segment, or no wider than an arc may be, and no
/// tighter than aMinRadius.
bool partsOk( const BIARC& aB, double aMinRadius )
{
    for( const PART* p : { &aB.m_first, &aB.m_second } )
    {
        if( p->m_line || p->Sagitta() < STRAIGHT_SAGITTA )
            continue;

        if( p->m_radius > MAX_ARC_RADIUS )
            return false;

        if( aMinRadius > 0.0 && p->m_radius < aMinRadius * ( 1.0 - RADIUS_SLACK ) )
            return false;
    }

    return true;
}


void emit( SHAPE_LINE_CHAIN& aChain, const BIARC& aB, const VECTOR2I& aEnd )
{
    const VECTOR2I j = grid( aB.m_first.m_b );

    if( j != aChain.CLastPoint() && j != aEnd )
    {
        AppendArc( aChain, grid( aB.m_first.Mid() ), j );
        AppendArc( aChain, grid( aB.m_second.Mid() ), aEnd );
    }
    else
    {
        // Too short to keep apart: one arc through the joint
        AppendArc( aChain, j == aEnd ? grid( aB.m_first.Mid() ) : grid( aB.m_second.Mid() ),
                   aEnd );
    }
}


/// The unit tangent of aCurve at aS, worked out inside [ aLo, aHi ] (second order).
VECTOR2D tangent( const CURVE& aCurve, double aS, double aLo, double aHi )
{
    const double h = std::min( TANGENT_STEP, std::max( 1e-3, ( aHi - aLo ) / 4.0 ) );

    if( aS - h < aLo )
        return unit( aCurve( aS ) * -3.0 + aCurve( aS + h ) * 4.0 - aCurve( aS + 2.0 * h ) );

    if( aS + h > aHi )
        return unit( aCurve( aS ) * 3.0 - aCurve( aS - h ) * 4.0 + aCurve( aS - 2.0 * h ) );

    return unit( aCurve( aS + h ) - aCurve( aS - h ) );
}


/// Does aB lie within aTolerance of aCurve between aS0 and aS1?
bool fitsCurve( const BIARC& aB, const CURVE& aCurve, double aS0, double aS1, double aTolerance )
{
    if( !aB.m_ok || !partsOk( aB, 0.0 ) )
        return false;

    for( int k = 1; k <= SAMPLES; k++ )
    {
        const double s = aS0 + ( aS1 - aS0 ) * k / ( SAMPLES + 1.0 );

        if( aB.Distance( aCurve( s ) ) > aTolerance )
            return false;
    }

    return true;
}


void fitCurve( SHAPE_LINE_CHAIN& aChain, const CURVE& aCurve, double aS0, double aS1,
               const VECTOR2I& aEnd, double aTolerance, double aLo, double aHi, int aDepth )
{
    const VECTOR2D p0( aChain.CLastPoint() );
    const VECTOR2D p1( aEnd );

    if( p0 == p1 )
        return;

    const BIARC b = biarc( p0, tangent( aCurve, aS0, aLo, aHi ), p1,
                           tangent( aCurve, aS1, aLo, aHi ) );

    if( fitsCurve( b, aCurve, aS0, aS1, aTolerance ) )
    {
        emit( aChain, b, aEnd );
        return;
    }

    if( aDepth >= MAX_DEPTH || ( p1 - p0 ).EuclideanNorm() < MIN_ARC_CHORD )
    {
        AppendLine( aChain, aEnd );
        return;
    }

    const double   mid = ( aS0 + aS1 ) / 2.0;
    const VECTOR2I at = grid( aCurve( mid ) );

    fitCurve( aChain, aCurve, aS0, mid, at, aTolerance, aLo, aHi, aDepth + 1 );
    fitCurve( aChain, aCurve, mid, aS1, aEnd, aTolerance, aLo, aHi, aDepth + 1 );
}


void nodes( const std::vector<CURVE>& aCurves, double aS0, double aS1, double aTolerance,
            double aLo, double aHi, int aDepth, std::vector<double>& aOut )
{
    bool ok = true;

    for( const CURVE& curve : aCurves )
    {
        const VECTOR2D p0 = curve( aS0 );
        const VECTOR2D p1 = curve( aS1 );

        if( ( p1 - p0 ).EuclideanNorm() < MIN_ARC_CHORD )
            continue;

        const BIARC b = biarc( p0, tangent( curve, aS0, aLo, aHi ), p1,
                               tangent( curve, aS1, aLo, aHi ) );

        if( !fitsCurve( b, curve, aS0, aS1, aTolerance ) )
        {
            ok = false;
            break;
        }
    }

    if( ok || aDepth >= MAX_DEPTH )
    {
        aOut.push_back( aS1 );
        return;
    }

    const double mid = ( aS0 + aS1 ) / 2.0;

    nodes( aCurves, aS0, mid, aTolerance, aLo, aHi, aDepth + 1, aOut );
    nodes( aCurves, mid, aS1, aTolerance, aLo, aHi, aDepth + 1, aOut );
}

} // namespace


void AppendLine( SHAPE_LINE_CHAIN& aChain, const VECTOR2I& aEnd )
{
    const int n = aChain.PointCount();

    if( n > 0 && aChain.CLastPoint() == aEnd )
        return;

    // On from a straight it continues: the joint goes
    if( n >= 2 && !aChain.IsArcSegment( n - 2 ) && !aChain.IsPtOnArc( n - 1 ) )
    {
        const VECTOR2D a( aChain.CPoint( n - 2 ) );
        const VECTOR2D b( aChain.CPoint( n - 1 ) );
        const VECTOR2D c( aEnd );

        if( ( b - a ).Dot( c - b ) > 0.0 && segmentDistance( a, c, b ) <= COLLINEAR )
        {
            aChain.SetPoint( n - 1, aEnd );
            return;
        }
    }

    aChain.Append( aEnd );
}


void AppendArc( SHAPE_LINE_CHAIN& aChain, const VECTOR2I& aMid, const VECTOR2I& aEnd )
{
    if( aChain.PointCount() == 0 )
    {
        aChain.Append( aEnd );
        return;
    }

    const VECTOR2I a = aChain.CLastPoint();

    if( a == aEnd )
        return;

    const VECTOR2D chord = VECTOR2D( aEnd ) - VECTOR2D( a );
    const VECTOR2D toMid = VECTOR2D( aMid ) - VECTOR2D( a );
    const double   length = chord.EuclideanNorm();
    const double   sagitta = std::abs( cross( chord, toMid ) ) / length;
    const double   along = toMid.Dot( chord ) / length;

    if( length < MIN_ARC_CHORD || sagitta < STRAIGHT_SAGITTA || along <= 0.0 || along >= length )
    {
        AppendLine( aChain, aEnd );
        return;
    }

    const double radius = ( length * length / 4.0 + sagitta * sagitta ) / ( 2.0 * sagitta );

    if( radius > MAX_ARC_RADIUS )
    {
        AppendLine( aChain, aEnd );
        return;
    }

    // Drawn as at least two chords, or the chain would take it for a segment
    const int error = std::max( 1, std::min( SHAPE_ARC::DefaultAccuracyForPCB() / 5,
                                             (int) ( sagitta / 2.0 ) ) );

    aChain.Append( SHAPE_ARC( a, aMid, aEnd, 0 ), error );
}


std::vector<double> Nodes( const std::vector<CURVE>& aCurves, double aS0, double aS1,
                           double aTolerance )
{
    std::vector<double> out = { aS0 };

    if( aS1 > aS0 )
        nodes( aCurves, aS0, aS1, aTolerance, aS0, aS1, 0, out );

    return out;
}


void AppendCurve( SHAPE_LINE_CHAIN& aChain, const CURVE& aCurve, double aS0, double aS1,
                  const VECTOR2I& aEnd, double aTolerance, const std::vector<double>& aNodes,
                  double aLo, double aHi )
{
    // Within a tenth of a nanometre of an end is the end
    constexpr double EPSILON = 0.1;

    double from = aS0;

    for( double node : aNodes )
    {
        if( node <= from + EPSILON || node >= aS1 - EPSILON )
            continue;

        fitCurve( aChain, aCurve, from, node, grid( aCurve( node ) ), aTolerance, aLo, aHi, 0 );
        from = node;
    }

    fitCurve( aChain, aCurve, from, aS1, aEnd, aTolerance, aLo, aHi, 0 );
}


namespace
{

SHAPE_LINE_CHAIN fromChords( const SHAPE_LINE_CHAIN& aChords, double aTolerance,
                             double aMinRadius, double aCornerTurn,
                             const VECTOR2D& aStartTangent, const VECTOR2D& aEndTangent,
                             double aChordError );

} // namespace


SHAPE_LINE_CHAIN FromChords( const SHAPE_LINE_CHAIN& aChords, double aTolerance,
                             double aMinRadius, double aCornerTurn,
                             const VECTOR2D& aStartTangent, const VECTOR2D& aEndTangent,
                             double aChordError )
{
    // A pure function of its inputs, asked again for every fan a rebuild takes from the bundle
    // before: the answers are kept (a few thousand, then forgotten all at once)
    static std::mutex                                    lock;
    static std::unordered_map<uint64_t, SHAPE_LINE_CHAIN> memo;

    uint64_t h = 1469598103934665603ULL;

    auto mix =
            [&]( uint64_t aV )
            {
                h ^= aV + 0x9e3779b97f4a7c15ULL + ( h << 6 ) + ( h >> 2 );
            };

    auto mixDouble =
            [&]( double aV )
            {
                uint64_t bits = 0;
                std::memcpy( &bits, &aV, sizeof( bits ) );
                mix( bits );
            };

    for( int i = 0; i < aChords.PointCount(); i++ )
    {
        mix( (uint64_t) (uint32_t) aChords.CPoint( i ).x );
        mix( (uint64_t) (uint32_t) aChords.CPoint( i ).y );
    }

    mix( aChords.PointCount() );
    mix( aChords.ArcCount() );

    for( double v : { aTolerance, aMinRadius, aCornerTurn, aStartTangent.x, aStartTangent.y,
                      aEndTangent.x, aEndTangent.y, aChordError } )
    {
        mixDouble( v );
    }

    {
        std::lock_guard<std::mutex> guard( lock );

        if( auto it = memo.find( h ); it != memo.end() )
            return it->second;
    }

    SHAPE_LINE_CHAIN out = fromChords( aChords, aTolerance, aMinRadius, aCornerTurn,
                                       aStartTangent, aEndTangent, aChordError );

    std::lock_guard<std::mutex> guard( lock );

    if( memo.size() > 4096 )
        memo.clear();

    memo.emplace( h, out );
    return out;
}


namespace
{

SHAPE_LINE_CHAIN fromChords( const SHAPE_LINE_CHAIN& aChords, double aTolerance,
                             double aMinRadius, double aCornerTurn,
                             const VECTOR2D& aStartTangent, const VECTOR2D& aEndTangent,
                             double aChordError )
{
    if( aChords.ArcCount() > 0 || aChords.PointCount() < 3 )
        return aChords;

    const double chordError = aChordError > 0.0 ? aChordError : aTolerance;

    std::vector<VECTOR2I> pts;

    for( int i = 0; i < aChords.PointCount(); i++ )
    {
        if( pts.empty() || pts.back() != aChords.CPoint( i ) )
            pts.push_back( aChords.CPoint( i ) );
    }

    const int n = (int) pts.size();

    if( n < 3 )
        return aChords;

    auto p =
            [&]( int aI )
            {
                return VECTOR2D( pts[aI] );
            };

    auto turn =
            [&]( int aI )
            {
                const VECTOR2D a = p( aI ) - p( aI - 1 );
                const VECTOR2D b = p( aI + 1 ) - p( aI );
                return std::abs( std::atan2( cross( a, b ), a.Dot( b ) ) );
            };

    // Corners split the chain into smooth runs
    std::vector<int> breaks = { 0 };

    for( int i = 1; i + 1 < n; i++ )
    {
        if( turn( i ) > aCornerTurn )
            breaks.push_back( i );
    }

    breaks.push_back( n - 1 );

    // The tangent at each vertex of a run [ aA, aB ]: the circle's through it and its
    // neighbours (exact on a circle); at the run's ends, the circle's through it and the next
    // two, or the first chord's when that is a straight
    auto tangentAt =
            [&]( int aI, int aA, int aB ) -> VECTOR2D
            {
                if( aB - aA < 2 )
                    return unit( p( aB ) - p( aA ) );

                if( aI > aA && aI < aB )
                {
                    const VECTOR2D d1 = p( aI ) - p( aI - 1 );
                    const VECTOR2D d2 = p( aI + 1 ) - p( aI );
                    const double   l1 = d1.EuclideanNorm();
                    const double   l2 = d2.EuclideanNorm();

                    if( l1 > STRAIGHT_RATIO * l2 )
                        return d1 / l1;

                    if( l2 > STRAIGHT_RATIO * l1 )
                        return d2 / l2;

                    return unit( d1 * ( l2 / l1 ) + d2 * ( l1 / l2 ) );
                }

                // An end: the next two vertices' circle (its first chord, when a straight)
                const int      dir = aI == aA ? 1 : -1;
                const VECTOR2D a = p( aI );
                const VECTOR2D b = p( aI + dir );
                const VECTOR2D c = p( aI + 2 * dir );
                const double   l1 = ( b - a ).EuclideanNorm();
                const double   l2 = ( c - b ).EuclideanNorm();
                const VECTOR2D u = unit( b - a );

                if( l1 > STRAIGHT_RATIO * l2 )
                    return dir > 0 ? u : -u;

                const VECTOR2D d1 = b - a;
                const VECTOR2D d2 = c - b;
                const VECTOR2D tb = unit( d1 * ( l2 / l1 ) + d2 * ( l1 / l2 ) );
                const VECTOR2D ta = u * ( 2.0 * u.Dot( tb ) ) - tb;

                return dir > 0 ? ta : -ta;
            };

    SHAPE_LINE_CHAIN out;
    out.Append( pts.front() );

    for( size_t r = 0; r + 1 < breaks.size(); r++ )
    {
        const int a = breaks[r];
        const int b = breaks[r + 1];

        std::vector<VECTOR2D> tangents( b - a + 1 );

        for( int i = a; i <= b; i++ )
            tangents[i - a] = tangentAt( i, a, b );

        // The chain's own ends, when the copper either side says which way it goes there
        auto hint =
                [&]( const VECTOR2D& aHint, int aI, const VECTOR2D& aChord )
                {
                    if( aHint.EuclideanNorm() > 0.5 && aChord.EuclideanNorm() > 0.0
                        && std::abs( std::atan2( cross( aHint, aChord ), aHint.Dot( aChord ) ) )
                                   <= aCornerTurn )
                    {
                        tangents[aI - a] = unit( aHint );
                    }
                };

        if( a == 0 )
            hint( aStartTangent, a, p( a + 1 ) - p( a ) );

        if( b == n - 1 )
            hint( aEndTangent, b, p( b ) - p( b - 1 ) );

        // No arc tighter than the least radius, or than the chords themselves bend where they
        // bend tighter (a fallback's corner rounded to what fits): per vertex, the least an arc
        // over it may turn on
        std::vector<double> leastAt( b - a + 1, aMinRadius );

        for( int k = a + 1; k < b && aMinRadius > 0.0; k++ )
        {
            const VECTOR2D d1 = p( k ) - p( k - 1 );
            const VECTOR2D d2 = p( k + 1 ) - p( k );
            const VECTOR2D d3 = p( k + 1 ) - p( k - 1 );
            const double   area = std::abs( cross( d1, d2 ) );

            if( area <= 0.0 )
                continue;

            const double r = d1.EuclideanNorm() * d2.EuclideanNorm() * d3.EuclideanNorm()
                             / ( 2.0 * area );

            if( r < aMinRadius )
            {
                for( int q = std::max( a, k - 1 ); q <= std::min( b, k + 1 ); q++ )
                    leastAt[q - a] = std::min( leastAt[q - a], r );
            }
        }

        // From vertex aI leaving along aT to vertex aJ: a biarc arriving along aJ's tangent, or
        // else one arc (whatever way it arrives); within the tolerance of the vertices between
        // and near the chords, no tighter than the least radius
        auto fits =
                [&]( int aI, int aJ, const VECTOR2D& aT, BIARC& aOut )
                {
                    double least = aMinRadius;

                    for( int k = aI; k <= aJ; k++ )
                        least = std::min( least, leastAt[k - a] );

                    auto within =
                            [&]( const BIARC& aB )
                            {
                                if( !aB.m_ok || !partsOk( aB, least ) )
                                    return false;

                                for( int k = aI + 1; k < aJ; k++ )
                                {
                                    if( aB.Distance( p( k ) ) > aTolerance )
                                        return false;
                                }

                                // Between the vertices the curve stands off its chord by at most
                                // the chords' own error: no further than that past the tolerance
                                for( int k = aI; k < aJ; k++ )
                                {
                                    if( aB.Distance( ( p( k ) + p( k + 1 ) ) / 2.0 )
                                        > aTolerance + chordError )
                                    {
                                        return false;
                                    }
                                }

                                return true;
                            };

                    aOut = biarc( p( aI ), aT, p( aJ ), tangents[aJ - a] );

                    if( within( aOut ) )
                        return true;

                    aOut = BIARC();
                    aOut.m_first = tangentArc( p( aI ), aT, p( aJ ) );
                    aOut.m_second = aOut.m_first;
                    aOut.m_single = true;
                    aOut.m_ok = aOut.m_first.m_line || std::abs( aOut.m_first.m_sweep ) <= M_PI / 2.0;

                    // One arc arrives its own way: near the curve's, or the next piece leaves
                    // off it (the end of the run excepted)
                    if( aJ < b )
                    {
                        const VECTOR2D end = aOut.m_first.m_line
                                                     ? aT
                                                     : rotate( aT, aOut.m_first.m_sweep );
                        const VECTOR2D want = tangents[aJ - a];

                        if( std::abs( std::atan2( cross( end, want ), end.Dot( want ) ) ) > SINGLE_TURN )
                            return false;
                    }

                    return within( aOut );
                };

        SHAPE_LINE_CHAIN run;
        bool             chords = false;
        VECTOR2D         along = tangents[0];

        run.Append( pts[a] );

        for( int i = a; i < b; )
        {
            BIARC best;
            int   reach = i + 1;
            bool  ok = fits( i, reach, along, best );

            // As far as it fits: doubling, then halving back
            if( ok )
            {
                int   step = 1;
                int   bad = -1;
                BIARC trial;

                while( reach < b )
                {
                    const int j = std::min( b, reach + step );

                    if( fits( i, j, along, trial ) )
                    {
                        reach = j;
                        best = trial;
                        step *= 2;
                    }
                    else
                    {
                        bad = j;
                        break;
                    }
                }

                while( bad > reach + 1 )
                {
                    const int j = ( reach + bad ) / 2;

                    if( fits( i, j, along, trial ) )
                    {
                        reach = j;
                        best = trial;
                    }
                    else
                    {
                        bad = j;
                    }
                }

                // The next piece leaves the way this one arrives: tangent where they meet
                if( best.m_single )
                {
                    AppendArc( run, grid( best.m_first.Mid() ), pts[reach] );
                    along = best.m_first.m_line ? along : unit( rotate( along, best.m_first.m_sweep ) );
                }
                else
                {
                    emit( run, best, pts[reach] );
                    along = tangents[reach - a];
                }
            }
            else if( std::abs( std::atan2( cross( along, p( i + 1 ) - p( i ) ),
                                           along.Dot( p( i + 1 ) - p( i ) ) ) ) <= CHORD_TURN )
            {
                // Not one chord's worth fits, the chord nearly along the way the copper goes:
                // that chord, the next piece leaving along it (a turn no sharper than the
                // chords' own)
                AppendLine( run, pts[reach] );
                along = unit( p( i + 1 ) - p( i ) );
            }
            else
            {
                // Else the run stays its chords, as without arcs, rather than kink
                chords = true;
                break;
            }

            i = reach;
        }

        if( chords )
        {
            for( int k = a + 1; k <= b; k++ )
                AppendLine( out, pts[k] );
        }
        else
        {
            out.Append( run );
        }
    }

    return out;
}

} // namespace


int Pieces( const SHAPE_LINE_CHAIN& aChain )
{
    return aChain.ShapeCount();
}


namespace
{

void primitives( const SHAPE_LINE_CHAIN& aChain, std::vector<SEG>& aSegs,
                 std::vector<const SHAPE_ARC*>& aArcs )
{
    for( int k = 0; k < aChain.SegmentCount(); k++ )
    {
        if( !aChain.IsArcSegment( k ) )
            aSegs.push_back( aChain.CSegment( k ) );
    }

    for( const SHAPE_ARC& arc : aChain.CArcs() )
        aArcs.push_back( &arc );
}

} // namespace


STROKES::STROKES( const SHAPE_LINE_CHAIN& aChain )
{
    primitives( aChain, m_segs, m_arcs );

    for( const SEG& seg : m_segs )
    {
        BOX2I box( seg.A );
        box.Merge( seg.B );
        m_segBoxes.push_back( box );
    }

    for( const SHAPE_ARC* arc : m_arcs )
    {
        m_arcBoxes.push_back( arc->BBox() );
        m_centres.push_back( VECTOR2D( arc->GetCenter() ) );
        m_radii.push_back( arc->GetRadius() );
    }

    m_box = aChain.BBox();
}


double Distance( const STROKES& aA, const STROKES& aB, double aWithin )
{
    const int reach = (int) std::ceil( aWithin ) + 1;

    BOX2I outer = aA.m_box;
    outer.Inflate( reach );

    if( !outer.Intersects( aB.m_box ) )
        return aWithin;

    double   best = aWithin;
    VECTOR2I pa;
    VECTOR2I pb;
    int64_t  d2 = 0;

    auto near =
            [reach]( BOX2I aBox, const BOX2I& aOther )
            {
                aBox.Inflate( reach );
                return aBox.Intersects( aOther );
            };

    // An arc's circle keeps all of a segment, or of another arc's circle, that far off: no
    // nearer point to look for (concentric lanes a pitch apart, mostly)
    auto circleFar =
            [&]( const VECTOR2D& aC, double aR, const SEG& aSeg )
            {
                const double d = segmentDistance( VECTOR2D( aSeg.A ), VECTOR2D( aSeg.B ), aC );
                const double far = std::max( ( VECTOR2D( aSeg.A ) - aC ).EuclideanNorm(),
                                             ( VECTOR2D( aSeg.B ) - aC ).EuclideanNorm() );

                return d >= aR + reach || far <= aR - reach;
            };

    auto circlesFar =
            [&]( const VECTOR2D& aC1, double aR1, const VECTOR2D& aC2, double aR2 )
            {
                const double d = ( aC1 - aC2 ).EuclideanNorm();
                return d >= aR1 + aR2 + reach || d + std::min( aR1, aR2 ) + reach <= std::max( aR1, aR2 );
            };

    for( size_t i = 0; i < aA.m_segs.size(); i++ )
    {
        if( !near( aA.m_segBoxes[i], aB.m_box ) )
            continue;

        for( size_t j = 0; j < aB.m_segs.size(); j++ )
        {
            if( near( aA.m_segBoxes[i], aB.m_segBoxes[j] ) )
                best = std::min( best, (double) aA.m_segs[i].Distance( aB.m_segs[j] ) );
        }

        for( size_t j = 0; j < aB.m_arcs.size(); j++ )
        {
            if( !near( aA.m_segBoxes[i], aB.m_arcBoxes[j] )
                || circleFar( aB.m_centres[j], aB.m_radii[j], aA.m_segs[i] ) )
            {
                continue;
            }

            d2 = std::numeric_limits<int64_t>::max();
            aB.m_arcs[j]->NearestPoints( aA.m_segs[i], pb, pa, d2 );

            if( d2 < std::numeric_limits<int64_t>::max() )
                best = std::min( best, std::sqrt( (double) d2 ) );
        }
    }

    for( size_t i = 0; i < aA.m_arcs.size(); i++ )
    {
        if( !near( aA.m_arcBoxes[i], aB.m_box ) )
            continue;

        for( size_t j = 0; j < aB.m_segs.size(); j++ )
        {
            if( !near( aA.m_arcBoxes[i], aB.m_segBoxes[j] )
                || circleFar( aA.m_centres[i], aA.m_radii[i], aB.m_segs[j] ) )
            {
                continue;
            }

            d2 = std::numeric_limits<int64_t>::max();
            aA.m_arcs[i]->NearestPoints( aB.m_segs[j], pa, pb, d2 );

            if( d2 < std::numeric_limits<int64_t>::max() )
                best = std::min( best, std::sqrt( (double) d2 ) );
        }

        for( size_t j = 0; j < aB.m_arcs.size(); j++ )
        {
            if( !near( aA.m_arcBoxes[i], aB.m_arcBoxes[j] )
                || circlesFar( aA.m_centres[i], aA.m_radii[i], aB.m_centres[j], aB.m_radii[j] ) )
            {
                continue;
            }

            d2 = std::numeric_limits<int64_t>::max();
            aA.m_arcs[i]->NearestPoints( *aB.m_arcs[j], pa, pb, d2 );

            if( d2 < std::numeric_limits<int64_t>::max() )
                best = std::min( best, std::sqrt( (double) d2 ) );
        }
    }

    return best;
}


double Distance( const STROKES& aA, const VECTOR2I& aP, double aWithin )
{
    const int reach = (int) std::ceil( aWithin ) + 1;
    BOX2I     at( aP );

    at.Inflate( reach );

    if( !at.Intersects( aA.m_box ) )
        return aWithin;

    double best = aWithin;

    for( size_t i = 0; i < aA.m_segs.size(); i++ )
    {
        if( at.Intersects( aA.m_segBoxes[i] ) )
            best = std::min( best, (double) aA.m_segs[i].Distance( aP ) );
    }

    for( size_t i = 0; i < aA.m_arcs.size(); i++ )
    {
        if( at.Intersects( aA.m_arcBoxes[i] ) )
        {
            best = std::min( best, ( VECTOR2D( aA.m_arcs[i]->NearestPoint( aP ) ) - VECTOR2D( aP ) )
                                           .EuclideanNorm() );
        }
    }

    return best;
}


double Distance( const SHAPE_LINE_CHAIN& aA, const SHAPE_LINE_CHAIN& aB )
{
    std::vector<SEG>              segsA;
    std::vector<SEG>              segsB;
    std::vector<const SHAPE_ARC*> arcsA;
    std::vector<const SHAPE_ARC*> arcsB;

    primitives( aA, segsA, arcsA );
    primitives( aB, segsB, arcsB );

    double   best = std::numeric_limits<double>::max();
    VECTOR2I pa;
    VECTOR2I pb;
    int64_t  d2 = 0;

    for( const SEG& a : segsA )
    {
        for( const SEG& b : segsB )
            best = std::min( best, (double) a.Distance( b ) );

        for( const SHAPE_ARC* b : arcsB )
        {
            b->NearestPoints( a, pb, pa, d2 );

            if( d2 < std::numeric_limits<int64_t>::max() )
                best = std::min( best, std::sqrt( (double) d2 ) );
        }
    }

    for( const SHAPE_ARC* a : arcsA )
    {
        for( const SEG& b : segsB )
        {
            a->NearestPoints( b, pa, pb, d2 );

            if( d2 < std::numeric_limits<int64_t>::max() )
                best = std::min( best, std::sqrt( (double) d2 ) );
        }

        for( const SHAPE_ARC* b : arcsB )
        {
            a->NearestPoints( *b, pa, pb, d2 );

            if( d2 < std::numeric_limits<int64_t>::max() )
                best = std::min( best, std::sqrt( (double) d2 ) );
        }
    }

    return best;
}


double Distance( const SHAPE_LINE_CHAIN& aChain, const VECTOR2I& aP )
{
    std::vector<SEG>              segs;
    std::vector<const SHAPE_ARC*> arcs;

    primitives( aChain, segs, arcs );

    double best = std::numeric_limits<double>::max();

    for( const SEG& s : segs )
        best = std::min( best, (double) s.Distance( aP ) );

    for( const SHAPE_ARC* a : arcs )
        best = std::min( best, ( VECTOR2D( a->NearestPoint( aP ) ) - VECTOR2D( aP ) ).EuclideanNorm() );

    return best;
}


std::vector<SEG> Segments( const SHAPE_LINE_CHAIN& aChain, int aError )
{
    std::vector<SEG>              segs;
    std::vector<const SHAPE_ARC*> arcs;

    primitives( aChain, segs, arcs );

    for( const SHAPE_ARC* a : arcs )
    {
        const SHAPE_LINE_CHAIN chords = a->ConvertToPolyline( std::max( 1, aError ) );

        for( int k = 0; k < chords.SegmentCount(); k++ )
            segs.push_back( chords.CSegment( k ) );
    }

    return segs;
}

} // namespace BRAID_ARCS

} // namespace PNS
