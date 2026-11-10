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

#include "pns_braid_fan.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <map>
#include <mutex>
#include <set>
#include <unordered_map>

#include <math/util.h>

namespace PNS {

namespace {

/// Most staggers tried per net and shape.
constexpr int MAX_STAGGERS = 24;

/// Staggers tried for each via spot of a hop.
constexpr int MAX_HOP_STAGGERS = 8;

/// Via spots tried out of the lane and near the pad, for a hop.
constexpr int MAX_VIA_SPOTS = 6;

/// The via fan keeps this much (IU, a micrometre) beyond every spacing: its spots are rounded
/// to the grid, and a spacing met exactly would fail by the rounding.
constexpr int VIA_FAN_SLACK = 1000;

/// Samples along a curve, from which its chords are chosen.
constexpr int DENSE = 256;

/// A delta's chords are halved around a too sharp turn at most this many times over.
constexpr int MAX_REFINE_ROUNDS = 8;

/// A delta's neighbouring curves are compared chord by chord this many picks either side.
constexpr int DELTA_GAP_WINDOW = 8;

/// Exit directions closer than this are one direction: their pads are one row for the delta.
constexpr double SAME_EXIT = M_PI / 60.0;


VECTOR2D unitOf( const VECTOR2D& aV )
{
    const double n = aV.EuclideanNorm();
    return n > 0.0 ? aV / n : VECTOR2D( 0, 0 );
}


double crossOf( const VECTOR2D& aA, const VECTOR2D& aB )
{
    return aA.x * aB.y - aA.y * aB.x;
}


VECTOR2D leftOf( const VECTOR2D& aT )
{
    return VECTOR2D( -aT.y, aT.x );
}


/// The angle between two directions, 0 to pi.
double angleOf( const VECTOR2D& aA, const VECTOR2D& aB )
{
    return std::abs( std::atan2( crossOf( aA, aB ), aA.Dot( aB ) ) );
}


/**
 * angleOf( aA, aB ) > aLimit, aTanLimit being tan( aLimit ): the clear cases (well inside or
 * well past the limit, by a millionth) told from the cross and dot products alone, the rest
 * by angleOf() itself, so the answer is always angleOf()'s.
 */
bool turnsPast( const VECTOR2D& aA, const VECTOR2D& aB, double aLimit, double aTanLimit )
{
    const double d = aA.Dot( aB );

    if( d > 0.0 && aLimit > 0.0 && aLimit < 1.5 )
    {
        const double c = std::abs( crossOf( aA, aB ) );

        if( c < d * aTanLimit * ( 1.0 - 1e-6 ) )
            return false;

        if( c > d * aTanLimit * ( 1.0 + 1e-6 ) )
            return true;
    }

    return angleOf( aA, aB ) > aLimit;
}


VECTOR2D rotated( const VECTOR2D& aV, double aAngle )
{
    const double c = std::cos( aAngle );
    const double s = std::sin( aAngle );
    return VECTOR2D( aV.x * c - aV.y * s, aV.x * s + aV.y * c );
}


VECTOR2I grid( const VECTOR2D& aP )
{
    return VECTOR2I( KiROUND( aP.x ), KiROUND( aP.y ) );
}


/// The pad's own x axis.
VECTOR2D axisOf( const BRAID_BUNDLE::PAD_END& aPad )
{
    return VECTOR2D( std::cos( aPad.m_orient ), std::sin( aPad.m_orient ) );
}


double smoothstep( double aU )
{
    if( aU <= 0.0 )
        return 0.0;

    if( aU >= 1.0 )
        return 1.0;

    return aU * aU * ( 3.0 - 2.0 * aU );
}


VECTOR2D bezierAt( const VECTOR2D aB[4], double aU )
{
    const double v = 1.0 - aU;
    return aB[0] * ( v * v * v ) + aB[1] * ( 3.0 * v * v * aU ) + aB[2] * ( 3.0 * v * aU * aU )
           + aB[3] * ( aU * aU * aU );
}


VECTOR2D bezierTangentAt( const VECTOR2D aB[4], double aU )
{
    const double v = 1.0 - aU;
    return ( aB[1] - aB[0] ) * ( 3.0 * v * v ) + ( aB[2] - aB[1] ) * ( 6.0 * v * aU )
           + ( aB[3] - aB[2] ) * ( 3.0 * aU * aU );
}


/// The radius of the circle through three points; the largest double when they are in line.
double radiusThrough( const VECTOR2D& aA, const VECTOR2D& aB, const VECTOR2D& aC )
{
    const double twiceArea = std::abs( crossOf( aB - aA, aC - aA ) );

    if( twiceArea < 1e-9 )
        return std::numeric_limits<double>::max();

    return ( aB - aA ).EuclideanNorm() * ( aC - aB ).EuclideanNorm()
           * ( aC - aA ).EuclideanNorm() / ( 2.0 * twiceArea );
}


/// Distance between segments aA0-aA1 and aB0-aB1; 0 when they cross.
double segDistance( const VECTOR2D& aA0, const VECTOR2D& aA1, const VECTOR2D& aB0,
                    const VECTOR2D& aB1 )
{
    auto toSeg =
            []( const VECTOR2D& aP, const VECTOR2D& aS0, const VECTOR2D& aS1 )
            {
                const VECTOR2D d = aS1 - aS0;
                const double   len2 = d.Dot( d );
                const double   t = len2 > 0.0 ? std::clamp( ( aP - aS0 ).Dot( d ) / len2, 0.0, 1.0 )
                                              : 0.0;

                return ( aS0 + d * t - aP ).EuclideanNorm();
            };

    const double d1 = crossOf( aA1 - aA0, aB0 - aA0 );
    const double d2 = crossOf( aA1 - aA0, aB1 - aA0 );
    const double d3 = crossOf( aB1 - aB0, aA0 - aB0 );
    const double d4 = crossOf( aB1 - aB0, aA1 - aB0 );

    if( ( ( d1 > 0 && d2 < 0 ) || ( d1 < 0 && d2 > 0 ) )
        && ( ( d3 > 0 && d4 < 0 ) || ( d3 < 0 && d4 > 0 ) ) )
    {
        return 0.0;
    }

    return std::min( { toSeg( aA0, aB0, aB1 ), toSeg( aA1, aB0, aB1 ), toSeg( aB0, aA0, aA1 ),
                       toSeg( aB1, aA0, aA1 ) } );
}


/// The closest two polylines come; aWindow > 0 compares only chords that many apart in index.
double polylineGap( const std::vector<VECTOR2D>& aA, const std::vector<VECTOR2D>& aB,
                    int aWindow = 0 )
{
    double best = std::numeric_limits<double>::max();

    for( size_t i = 0; i + 1 < aA.size(); i++ )
    {
        size_t j0 = 0;
        size_t j1 = aB.size() - 1;

        if( aWindow > 0 )
        {
            j0 = i > (size_t) aWindow ? i - aWindow : 0;
            j1 = std::min( aB.size() - 1, i + aWindow + 1 );
        }

        for( size_t j = j0; j + 1 <= j1 && j + 1 < aB.size(); j++ )
            best = std::min( best, segDistance( aA[i], aA[i + 1], aB[j], aB[j + 1] ) );
    }

    return best;
}

/**
 * Positions in order, neighbours at least aGap apart, each as near its target as that allows:
 * the least squared shift (pool adjacent violators on the targets less i gaps).
 */
std::vector<double> spreadApart( const std::vector<double>& aTargets, double aGap )
{
    struct BLOCK
    {
        double m_sum;
        int    m_count;
    };

    std::vector<BLOCK> blocks;

    for( size_t i = 0; i < aTargets.size(); i++ )
    {
        blocks.push_back( { aTargets[i] - i * aGap, 1 } );

        while( blocks.size() > 1
               && blocks[blocks.size() - 2].m_sum / blocks[blocks.size() - 2].m_count
                          > blocks.back().m_sum / blocks.back().m_count )
        {
            BLOCK top = blocks.back();
            blocks.pop_back();
            blocks.back().m_sum += top.m_sum;
            blocks.back().m_count += top.m_count;
        }
    }

    std::vector<double> out;

    for( const BLOCK& b : blocks )
    {
        for( int k = 0; k < b.m_count; k++ )
            out.push_back( b.m_sum / b.m_count + out.size() * aGap );
    }

    return out;
}

} // namespace


BRAID_FAN::BRAID_FAN( const BRAID_BUNDLE::PARAMS& aParams, const VECTOR2D& aOrigin,
                      const VECTOR2D& aOut ) :
        m_params( aParams ),
        m_fan( aParams.m_fan ),
        m_origin( aOrigin ),
        m_a( unitOf( aOut ) ),
        m_width( aParams.m_trackWidth ),
        m_clearance( aParams.m_clearance ),
        m_viaRadius( aParams.m_viaDiameter / 2 ),
        m_minRadius( MinRadius( aParams ) ),
        m_probes( 0 )
{
    m_n = VECTOR2D( -m_a.y, m_a.x );

    // The track runs straight out of its pad until its edge is a clearance clear of the pad's
    // face (and, curved, the run asked for); the staircase steps by a quarter of the spacing
    m_escape = m_width / 2.0 + m_clearance + ( curved() ? std::max( 0, m_fan.m_padRun ) : 0 );
    m_step = std::max( 1.0, ( m_width + m_clearance ) / 4.0 );
}


double BRAID_FAN::MinRadius( const BRAID_BUNDLE::PARAMS& aParams )
{
    // The body's innermost lane at a corner turns on one track pitch
    if( aParams.m_fan.m_minRadius < 0 )
        return std::max( 1, aParams.m_trackWidth + aParams.m_clearance );

    return std::max( 1, aParams.m_fan.m_minRadius );
}


double BRAID_FAN::PadExtent( const PAD_END& aPad, const VECTOR2D& aDir )
{
    if( aPad.m_size.x <= 0 && aPad.m_size.y <= 0 )
        return 0.0;

    if( aPad.m_round )
        return aPad.m_size.x / 2.0;

    const VECTOR2D u = axisOf( aPad );
    const VECTOR2D v( -u.y, u.x );

    return std::abs( aPad.m_size.x / 2.0 * u.Dot( aDir ) )
           + std::abs( aPad.m_size.y / 2.0 * v.Dot( aDir ) );
}


double BRAID_FAN::PadDistance( const PAD_END& aPad, const SEG& aSeg )
{
    if( aPad.m_size.x <= 0 && aPad.m_size.y <= 0 )
        return aSeg.Distance( aPad.m_pos );

    if( aPad.m_round )
        return std::max( 0.0, aSeg.Distance( aPad.m_pos ) - aPad.m_size.x / 2.0 );

    const VECTOR2D c( aPad.m_pos );
    const VECTOR2D u = axisOf( aPad );
    const VECTOR2D v( -u.y, u.x );
    const double   hx = aPad.m_size.x / 2.0;
    const double   hy = aPad.m_size.y / 2.0;

    auto inside =
            [&]( const VECTOR2I& aP )
            {
                const VECTOR2D d = VECTOR2D( aP ) - c;
                return std::abs( d.Dot( u ) ) <= hx && std::abs( d.Dot( v ) ) <= hy;
            };

    if( inside( aSeg.A ) || inside( aSeg.B ) )
        return 0.0;

    const VECTOR2I corners[4] = { grid( c + u * hx + v * hy ), grid( c - u * hx + v * hy ),
                                  grid( c - u * hx - v * hy ), grid( c + u * hx - v * hy ) };
    double best = std::numeric_limits<double>::max();

    for( int k = 0; k < 4; k++ )
        best = std::min( best, (double) aSeg.Distance( SEG( corners[k], corners[( k + 1 ) % 4] ) ) );

    return best;
}


VECTOR2D BRAID_FAN::ExitOf( const PAD_END& aPad, const VECTOR2D& aToward, const VECTOR2D& aOut )
{
    const VECTOR2D straight = -unitOf( aOut );
    const int      sx = aPad.m_size.x;
    const int      sy = aPad.m_size.y;

    // A point, a circle or a square pad has no long axis: straight toward the body
    if( aPad.m_round || std::max( sx, sy ) <= 0
        || std::abs( sx - sy ) < 0.2 * std::max( sx, sy ) )
    {
        return straight;
    }

    VECTOR2D axis = axisOf( aPad );

    if( sy > sx )
        axis = VECTOR2D( -axis.y, axis.x );

    const double along = axis.Dot( unitOf( aToward ) );

    // The long axis across the way to the body (a pad row along it): straight toward the body
    if( std::abs( along ) < 0.3 )
        return straight;

    return along > 0.0 ? axis : -axis;
}


/// BRAID_FAN::DeltaCurves(), worked out.
static std::vector<std::vector<VECTOR2D>> deltaCurvesOf( const BRAID_FAN_PARAMS& aFan,
                                                         double aMinRadius,
                                                         const VECTOR2D& aOrigin,
                                                         const VECTOR2D& aOut,
                                                         const VECTOR2D& aEnd,
                                                         const VECTOR2D& aIn,
                                                         const std::vector<double>& aLanes,
                                                         const std::vector<double>& aPads );


std::vector<std::vector<VECTOR2D>> BRAID_FAN::DeltaCurves( const BRAID_FAN_PARAMS& aFan,
                                                           double aMinRadius,
                                                           const VECTOR2D& aOrigin,
                                                           const VECTOR2D& aOut,
                                                           const VECTOR2D& aEnd,
                                                           const VECTOR2D& aIn,
                                                           const std::vector<double>& aLanes,
                                                           const std::vector<double>& aPads )
{
    // A pure function of its inputs, the same curves asked for again and again (the staggers
    // tried for each net, attempt after attempt, rebuild after rebuild): the answers are kept,
    // keyed by every input bit for bit (a few thousand, then forgotten all at once)
    struct KEY
    {
        std::vector<double> m_values;

        // Bit for bit (0.0 and -0.0 apart)
        bool operator==( const KEY& aOther ) const
        {
            return m_values.size() == aOther.m_values.size()
                   && std::memcmp( m_values.data(), aOther.m_values.data(),
                                   m_values.size() * sizeof( double ) ) == 0;
        }
    };

    struct KEY_HASH
    {
        size_t operator()( const KEY& aKey ) const
        {
            uint64_t h = 1469598103934665603ULL;

            for( double v : aKey.m_values )
            {
                uint64_t bits = 0;
                std::memcpy( &bits, &v, sizeof( bits ) );
                h ^= bits + 0x9e3779b97f4a7c15ULL + ( h << 6 ) + ( h >> 2 );
            }

            return (size_t) h;
        }
    };

    static std::mutex                                                          lock;
    static std::unordered_map<KEY, std::vector<std::vector<VECTOR2D>>, KEY_HASH> memo;

    KEY key;
    key.m_values = { aFan.m_handle, aFan.m_deltaStagger, (double) aFan.m_chordError,
                     (double) aFan.m_minChord, aFan.m_arcStep, aFan.m_maxAngle, aMinRadius,
                     aOrigin.x, aOrigin.y, aOut.x, aOut.y, aEnd.x, aEnd.y, aIn.x, aIn.y,
                     (double) aLanes.size(), (double) aPads.size() };
    key.m_values.insert( key.m_values.end(), aLanes.begin(), aLanes.end() );
    key.m_values.insert( key.m_values.end(), aPads.begin(), aPads.end() );

    {
        std::lock_guard<std::mutex> guard( lock );

        if( auto it = memo.find( key ); it != memo.end() )
            return it->second;
    }

    std::vector<std::vector<VECTOR2D>> out = deltaCurvesOf( aFan, aMinRadius, aOrigin, aOut, aEnd,
                                                            aIn, aLanes, aPads );

    std::lock_guard<std::mutex> guard( lock );

    if( memo.size() > 8192 )
        memo.clear();

    memo.emplace( std::move( key ), out );
    return out;
}


static std::vector<std::vector<VECTOR2D>> deltaCurvesOf( const BRAID_FAN_PARAMS& aFan,
                                                         double aMinRadius,
                                                         const VECTOR2D& aOrigin,
                                                         const VECTOR2D& aOut,
                                                         const VECTOR2D& aEnd,
                                                         const VECTOR2D& aIn,
                                                         const std::vector<double>& aLanes,
                                                         const std::vector<double>& aPads )
{
    const size_t                       count = aLanes.size();
    std::vector<std::vector<VECTOR2D>> out( count );

    if( count == 0 || aPads.size() != count )
        return out;

    // The centre curve: a cubic leaving aOrigin along aOut, reaching aEnd along aIn
    // The handles grow with the turn as a circular arc's would (a third of the chord straight
    // on, two thirds turning back), so a turn is round, not pinched
    const double   turn = angleOf( aOut, aIn );
    const double   round = turn < 1e-6 ? 1.0
                                       : 2.0 * std::tan( turn / 4.0 ) / std::sin( turn / 2.0 );
    const double   h = aFan.m_handle * round * ( aEnd - aOrigin ).EuclideanNorm();
    const VECTOR2D b[4] = { aOrigin, aOrigin + aOut * h, aEnd - aIn * h, aEnd };

    if( h <= 0.0 )
        return out;

    std::vector<VECTOR2D> centre( DENSE + 1 );
    std::vector<VECTOR2D> normal( DENSE + 1 );

    for( int j = 0; j <= DENSE; j++ )
    {
        const double u = (double) j / DENSE;
        VECTOR2D     t = j == 0 ? aOut : j == DENSE ? aIn : unitOf( bezierTangentAt( b, u ) );

        centre[j] = bezierAt( b, u );
        normal[j] = leftOf( t );
    }

    // Each net's offset from it blends from its lane's to its pad's, as a smoothstep: the body's
    // spreads do so
    // Each net starts to spread when its turn comes: the one shifting furthest each way first,
    // the rest later in proportion to how much less they shift (aFan.m_deltaStagger), as the
    // staircase's turns are staggered, so a net leaving its neighbour has its room before the
    // neighbour moves.  A smoothstep starts flat: no corner where a net starts to move.
    std::vector<int> start( count, 0 );
    double           furthest[2] = { 0.0, 0.0 };

    for( size_t k = 0; k < count; k++ )
    {
        const double shift = aPads[k] - aLanes[k];
        double&      most = furthest[shift > 0.0 ? 1 : 0];

        most = std::max( most, std::abs( shift ) );
    }

    const double stagger = std::clamp( aFan.m_deltaStagger, 0.0, 0.9 );

    for( size_t k = 0; k < count; k++ )
    {
        const double shift = aPads[k] - aLanes[k];
        const double most = furthest[shift > 0.0 ? 1 : 0];

        if( most > 0.0 )
            start[k] = KiROUND( DENSE * stagger * ( 1.0 - std::abs( shift ) / most ) );
    }

    auto offset =
            [&]( size_t aK, int aJ )
            {
                const double u = (double) ( aJ - start[aK] ) / ( DENSE - start[aK] );
                return aLanes[aK] + ( aPads[aK] - aLanes[aK] ) * smoothstep( u );
            };

    // Where the chords go: a vertex wherever a chord from the last one on would stray from the
    // centre or any net's way by more than the chord error (aFan.m_chordError, checked at its
    // quarter points), or turn more than the arc step, unless the chord would be shorter than
    // the shortest (aFan.m_minChord); and one a sample in from each end, so each net leaves
    // its lane and meets its pad's run straight on (tangent to both)
    std::vector<std::vector<VECTOR2D>> way( count + 1, std::vector<VECTOR2D>( DENSE + 1 ) );

    for( size_t k = 0; k <= count; k++ )
    {
        for( int j = 0; j <= DENSE; j++ )
            way[k][j] = k < count ? centre[j] + normal[j] * offset( k, j ) : centre[j];
    }

    const double tanArcStep = std::tan( aFan.m_arcStep );

    // (Any net straying, either way, is a stray: the cheap test first for every net, then the
    // turns, each of those settled without an arctangent where it is clear)
    auto strays =
            [&]( int aFrom, int aTo )
            {
                for( size_t k = 0; k <= count; k++ )
                {
                    const VECTOR2D& a = way[k][aFrom];
                    const VECTOR2D  d = way[k][aTo] - a;
                    const double    len = d.EuclideanNorm();

                    if( len < 1e-9 )
                        continue;

                    for( int q = 1; q < 4; q++ )
                    {
                        const int m = aFrom + ( aTo - aFrom ) * q / 4;

                        if( m <= aFrom || m >= aTo )
                            continue;

                        if( std::abs( crossOf( d, way[k][m] - a ) ) / len > aFan.m_chordError )
                            return true;
                    }
                }

                for( size_t k = 0; k <= count; k++ )
                {
                    const VECTOR2D& a = way[k][aFrom];
                    const VECTOR2D  d = way[k][aTo] - a;

                    if( d.EuclideanNorm() < 1e-9 )
                        continue;

                    if( turnsPast( way[k][aFrom + 1] - a, way[k][aTo] - way[k][aTo - 1],
                                   aFan.m_arcStep, tanArcStep ) )
                    {
                        return true;
                    }
                }

                return false;
            };

    auto shortChord =
            [&]( int aFrom, int aTo )
            {
                return ( centre[aTo] - centre[aFrom] ).EuclideanNorm() < aFan.m_minChord;
            };

    std::vector<int> picked = { 0, 1 };
    int              anchor = 1;

    for( int j = 2; j < DENSE - 1; j++ )
    {
        if( !shortChord( anchor, j ) && strays( anchor, j + 1 ) )
        {
            picked.push_back( j );
            anchor = j;
        }
    }

    picked.push_back( DENSE - 1 );
    picked.push_back( DENSE );

    // Neighbours start (and may end) at little more than the spacing: there the chords double
    // from the first sample on, as the body's spreads' do (its rampGrid()), since next to no
    // room is left to slope and a long chord would cut inside its curve toward its neighbour
    if( count > 1 )
    {
        std::set<int> starts( start.begin(), start.end() );

        for( int from : starts )
        {
            for( int j = 2; j < ( DENSE - from ) / 2; j *= ( from > 0 ? 4 : 2 ) )
                picked.push_back( from + j );

            if( from > 0 )
                picked.push_back( from );
        }

        for( int j = 2; j < DENSE / 2; j *= 2 )
            picked.push_back( DENSE - j );

        picked.push_back( DENSE / 2 );
        std::sort( picked.begin(), picked.end() );
        picked.erase( std::unique( picked.begin(), picked.end() ), picked.end() );
    }

    // The centre's chords, and each net's an offset of them: at each vertex along the bisector,
    // mitred, so nets keeping their offset keep it exactly, chord for chord (the body's lanes are
    // offsets of its spine so).  A net's own chords then turn by the centre's and by its
    // offset's change together: where that is more than the arc step, the chords either side
    // are halved, until none is
    std::vector<VECTOR2D> spine;

    auto build =
            [&]() -> bool
            {
                const size_t n = picked.size();

                spine.assign( n, VECTOR2D() );

                for( std::vector<VECTOR2D>& path : out )
                    path.clear();

                for( size_t i = 0; i < n; i++ )
                    spine[i] = centre[picked[i]];

                for( size_t i = 0; i < n; i++ )
                {
                    const VECTOR2D in = i == 0 ? aOut : unitOf( spine[i] - spine[i - 1] );
                    const VECTOR2D next = i + 1 == n ? aIn : unitOf( spine[i + 1] - spine[i] );
                    const VECTOR2D bisector = unitOf( leftOf( in ) + leftOf( next ) );
                    const double   mitre = bisector.Dot( leftOf( next ) );

                    if( mitre < 0.5 )
                        return false;

                    for( size_t k = 0; k < count; k++ )
                    {
                        const double o = offset( k, picked[i] ) / mitre;
                        out[k].push_back( spine[i] + bisector * o );
                    }
                }

                return true;
            };

    for( int round = 0; round < MAX_REFINE_ROUNDS; round++ )
    {
        if( !build() )
            return std::vector<std::vector<VECTOR2D>>( count );

        std::set<int> more;

        for( size_t k = 0; k < count; k++ )
        {
            const std::vector<VECTOR2D>& path = out[k];

            for( size_t i = 1; i + 1 < path.size(); i++ )
            {
                if( !turnsPast( path[i] - path[i - 1], path[i + 1] - path[i], aFan.m_arcStep,
                                tanArcStep ) )
                {
                    continue;
                }

                if( picked[i] - picked[i - 1] > 1 )
                    more.insert( ( picked[i] + picked[i - 1] ) / 2 );

                if( picked[i + 1] - picked[i] > 1 )
                    more.insert( ( picked[i + 1] + picked[i] ) / 2 );
            }
        }

        // The last round's chords stand as they are: refined further, the paths would have to
        // be built again (the paths, not the picks, are what is checked below)
        if( more.empty() || round + 1 == MAX_REFINE_ROUNDS )
            break;

        picked.insert( picked.end(), more.begin(), more.end() );
        std::sort( picked.begin(), picked.end() );
        picked.erase( std::unique( picked.begin(), picked.end() ), picked.end() );
    }

    // The paths as last built: every one has a vertex per pick (reading past them, when the
    // picks had grown after the last build, made this depend on whatever lay in memory)
    const size_t n = spine.size();

    // Each net's way, checked: no bend tighter than the minimum radius, never steeper across the
    // centre than the steepest angle, never turning back on it
    const double tolerance = 0.98;

    for( size_t k = 0; k < count; k++ )
    {
        std::vector<VECTOR2D>& path = out[k];
        bool                   good = true;

        for( size_t i = 1; i + 1 < n && good; i++ )
            good = radiusThrough( path[i - 1], path[i], path[i + 1] ) >= tolerance * aMinRadius;

        for( size_t i = 0; i + 1 < n && good; i++ )
        {
            const VECTOR2D along = unitOf( spine[i + 1] - spine[i] );
            const VECTOR2D chord = unitOf( path[i + 1] - path[i] );

            good = chord.Dot( along ) > 0.0 && angleOf( chord, along ) <= aFan.m_maxAngle + 1e-9;
        }

        if( !good )
            path.clear();
    }

    return out;
}


namespace {

/// BRAID_FAN::DeltaDepth(), worked out.
double deltaDepthOf( const BRAID_BUNDLE::PARAMS& aParams, const std::vector<double>& aLanes,
                     const std::vector<double>& aPads )
{
    const double infinite = std::numeric_limits<double>::max();
    const size_t count = aLanes.size();

    if( count == 0 || aPads.size() != count )
        return infinite;

    // The depth is a search over many trial deltas: they are drawn by the arc step alone (the
    // chord error is for the copper; planDelta() checks the delta as drawn)
    BRAID_FAN_PARAMS fan = aParams.m_fan;
    fan.m_chordError = std::numeric_limits<int>::max();

    const double radius = BRAID_FAN::MinRadius( aParams );
    const double            base = aParams.m_trackWidth + aParams.m_clearance;
    const double            spacing = base + std::max( 0, fan.m_spacingMargin );

    // The pads end in parallel runs: in the lanes' order, a spacing apart
    for( size_t k = 1; k < count; k++ )
    {
        if( aPads[k] - aPads[k - 1] < base || aLanes[k] - aLanes[k - 1] <= 0.0 )
            return infinite;
    }

    double mean = 0.0;
    double shift = 0.0;

    for( size_t k = 0; k < count; k++ )
        mean += aPads[k] / count;

    std::vector<double> pads( count );

    for( size_t k = 0; k < count; k++ )
    {
        pads[k] = aPads[k] - mean;
        shift = std::max( shift, std::abs( aPads[k] - aLanes[k] ) );
    }

    auto clean =
            [&]( double aDepth )
            {
                const std::vector<std::vector<VECTOR2D>> curves =
                        BRAID_FAN::DeltaCurves( fan, radius, VECTOR2D( 0, 0 ), VECTOR2D( 1, 0 ),
                                                VECTOR2D( aDepth, mean ), VECTOR2D( 1, 0 ),
                                                aLanes, pads );

                for( size_t k = 0; k < count; k++ )
                {
                    if( curves[k].empty() )
                        return false;

                    if( k == 0 )
                        continue;

                    // The margin where they spread: lanes at the track pitch have only its
                    // headroom
                    const double lanes = aLanes[k] - aLanes[k - 1];
                    const double need = std::max( base, std::min( spacing, lanes ) );

                    if( polylineGap( curves[k - 1], curves[k], 4 ) < need )
                        return false;
                }

                return true;
            };

    double hi = std::max( { 4.0 * radius, 2.0 * shift, 1.0 } );

    for( int k = 0; k < 8 && !clean( hi ); k++ )
        hi *= 2.0;

    if( !clean( hi ) )
        return infinite;

    double lo = 0.0;

    while( hi - lo > std::max( 1000.0, radius / 4.0 ) )
    {
        const double mid = ( lo + hi ) / 2.0;

        if( clean( mid ) )
            hi = mid;
        else
            lo = mid;
    }

    return hi;
}

} // namespace


double BRAID_FAN::DeltaDepth( const BRAID_BUNDLE::PARAMS& aParams,
                              const std::vector<double>& aLanes, const std::vector<double>& aPads )
{
    // Worked out once per input: a bundle is built several times over as it settles, its ends
    // the same each time
    std::vector<long long> key = { aParams.m_trackWidth, aParams.m_clearance,
                                   aParams.m_fan.m_minRadius, aParams.m_fan.m_spacingMargin,
                                   KiROUND( aParams.m_fan.m_maxAngle * 1e6 ),
                                   KiROUND( aParams.m_fan.m_arcStep * 1e6 ),
                                   aParams.m_fan.m_chordError, aParams.m_fan.m_minChord,
                                   KiROUND( aParams.m_fan.m_handle * 1e6 ),
                                   KiROUND( aParams.m_fan.m_deltaStagger * 1e6 ) };

    // Worked out from the offsets as keyed, a tenth of a micron: the depth is a function of the
    // key, so which caller asked first never changes the answer
    std::vector<double> lanes;
    std::vector<double> pads;

    for( size_t k = 0; k < aLanes.size() && k < aPads.size(); k++ )
    {
        key.push_back( std::llround( aLanes[k] / 100.0 ) );
        key.push_back( std::llround( aPads[k] / 100.0 ) );
        lanes.push_back( 100.0 * key[key.size() - 2] );
        pads.push_back( 100.0 * key.back() );
    }

    if( aLanes.size() != aPads.size() )
        key.push_back( -1 );

    static std::mutex                               lock;
    static std::map<std::vector<long long>, double> memo;

    {
        std::lock_guard<std::mutex> guard( lock );

        if( auto it = memo.find( key ); it != memo.end() )
            return it->second;
    }

    const double depth = aLanes.size() == aPads.size() ? deltaDepthOf( aParams, lanes, pads )
                                                        : std::numeric_limits<double>::max();

    std::lock_guard<std::mutex> guard( lock );

    if( memo.size() > 4096 )
        memo.clear();

    memo.emplace( std::move( key ), depth );
    return depth;
}


std::optional<BRAID_FAN::PIECE> BRAID_FAN::track( const std::vector<VECTOR2D>& aPts, int aLayer )
{
    std::vector<VECTOR2I> pts;

    for( const VECTOR2D& p : aPts )
    {
        const VECTOR2I g = grid( p );

        if( pts.empty() || pts.back() != g )
            pts.push_back( g );
    }

    // A track turning back on itself is no track
    for( size_t i = 1; i + 1 < pts.size(); i++ )
    {
        const VECTOR2D in = VECTOR2D( pts[i] - pts[i - 1] );
        const VECTOR2D out = VECTOR2D( pts[i + 1] - pts[i] );

        if( std::abs( crossOf( unitOf( in ), unitOf( out ) ) ) < 1e-6 && in.Dot( out ) < 0.0 )
            return std::nullopt;
    }

    // Vertices the track runs straight through, to the grid, go: every point dropped within a
    // unit of the chord that replaces it
    if( pts.size() > 2 )
    {
        std::vector<VECTOR2I> kept = { pts.front() };
        size_t                anchor = 0;

        for( size_t i = 1; i + 1 < pts.size(); i++ )
        {
            const SEG chord( pts[anchor], pts[i + 1] );
            bool      straight = true;

            for( size_t k = anchor + 1; k <= i && straight; k++ )
                straight = chord.Distance( pts[k] ) <= 1;

            if( !straight )
            {
                kept.push_back( pts[i] );
                anchor = i;
            }
        }

        kept.push_back( pts.back() );
        pts = std::move( kept );
    }

    if( pts.size() < 2 )
        return std::nullopt;

    PIECE piece;
    piece.m_kind = BRAID_BUNDLE::PIECE_KIND::TRACK;
    piece.m_layer = aLayer;
    piece.m_fan = true;

    for( const VECTOR2I& p : pts )
        piece.m_line.Append( p );

    return piece;
}


std::optional<std::vector<VECTOR2D>> BRAID_FAN::shaped( const VECTOR2D& aFrom, double aS,
                                                        const VECTOR2D& aDir, const VECTOR2D& aPad,
                                                        const VECTOR2D& aExit, double aTmin ) const
{
    const VECTOR2D q = aFrom + m_a * aS;
    const VECTOR2D r = aPad - q;
    const double   den = crossOf( aDir, aExit );

    if( std::abs( den ) < 1e-9 )
    {
        // Parallel: only straight in along the pad's own axis
        if( std::abs( crossOf( r, aDir ) ) < 2.0 && r.Dot( aDir ) >= aTmin && aExit.Dot( aDir ) < 0.0 )
            return std::vector<VECTOR2D>{ aFrom, q, aPad };

        return std::nullopt;
    }

    const double u = crossOf( r, aExit ) / den;
    const double t = crossOf( r, aDir ) / den;

    if( u < -0.5 || t < aTmin - 0.5 )
        return std::nullopt;

    return std::vector<VECTOR2D>{ aFrom, q, q + aDir * std::max( 0.0, u ), aPad };
}


std::optional<std::vector<VECTOR2D>> BRAID_FAN::curve( const VECTOR2D& aFrom, double aS,
                                                       const VECTOR2D& aPad, const VECTOR2D& aExit,
                                                       double aTmin ) const
{
    const VECTOR2D q = aFrom + m_a * aS;
    const VECTOR2D x = aPad + aExit * aTmin;

    // One net's delta: its own curve from out of its lane to its pad's run (round, or none,
    // however far it has to turn)
    const std::vector<std::vector<VECTOR2D>> c = DeltaCurves( m_fan, m_minRadius, q, m_a, x, -aExit,
                                                              { 0.0 }, { 0.0 } );

    if( c[0].empty() )
        return std::nullopt;

    std::vector<VECTOR2D> pts = { aFrom };

    pts.insert( pts.end(), c[0].begin(), c[0].end() );
    pts.push_back( aPad );
    return pts;
}


std::optional<std::vector<VECTOR2D>> BRAID_FAN::rounded( const std::vector<VECTOR2D>& aPts,
                                                         double aKeep ) const
{
    std::vector<VECTOR2D> p;

    for( const VECTOR2D& q : aPts )
    {
        if( p.empty() || ( q - p.back() ).EuclideanNorm() > 1.0 )
            p.push_back( q );
    }

    // In-line vertices go
    for( size_t i = 1; i + 1 < p.size(); )
    {
        if( std::abs( crossOf( unitOf( p[i] - p[i - 1] ), unitOf( p[i + 1] - p[i] ) ) ) < 1e-9
            && ( p[i] - p[i - 1] ).Dot( p[i + 1] - p[i] ) > 0.0 )
        {
            p.erase( p.begin() + i );
        }
        else
        {
            i++;
        }
    }

    if( p.size() < 3 )
        return p;

    // Each corner a fillet as large as its two segments allow (half of a segment shared with
    // the next corner, the first all of its own, the last all but the run out of the pad), up
    // to m_cornerRadii minimum radii; a corner that cannot take the minimum radius fails it
    const size_t          n = p.size();
    const double          biggest = std::max( 1.0, m_fan.m_cornerRadii ) * m_minRadius;
    std::vector<VECTOR2D> out = { p.front() };

    for( size_t i = 1; i + 1 < n; i++ )
    {
        const VECTOR2D tin = unitOf( p[i] - p[i - 1] );
        const VECTOR2D tout = unitOf( p[i + 1] - p[i] );
        const double   theta = angleOf( tin, tout );

        if( theta > M_PI - 1e-3 )
            return std::nullopt;

        const double lenIn = ( p[i] - p[i - 1] ).EuclideanNorm();
        const double lenOut = ( p[i + 1] - p[i] ).EuclideanNorm();
        const double availIn = i == 1 ? lenIn : lenIn / 2.0;
        const double availOut = i + 2 == n ? lenOut - aKeep : lenOut / 2.0;
        const double half = std::tan( theta / 2.0 );
        const double radius = std::min( std::min( availIn, availOut ) / half, biggest );

        if( radius < m_minRadius )
            return std::nullopt;

        const double   side = crossOf( tin, tout ) > 0.0 ? 1.0 : -1.0;
        const VECTOR2D a = p[i] - tin * ( radius * half );
        const VECTOR2D b = p[i] + tout * ( radius * half );
        const VECTOR2D centre = a + leftOf( tin ) * ( side * radius );
        const int      steps = std::max( 1, (int) std::ceil( theta / m_fan.ChordAngle( radius )
                                                             - 1e-6 ) );

        out.push_back( a );

        for( int k = 1; k < steps; k++ )
            out.push_back( centre + rotated( a - centre, side * theta * k / steps ) );

        out.push_back( b );
    }

    out.push_back( p.back() );
    return out;
}


std::vector<BRAID_FAN::FAN_PATH> BRAID_FAN::paths( const VECTOR2D& aFrom, const VECTOR2D& aTarget,
                                                   const VECTOR2D& aExit, double aTmin,
                                                   double aSFirst, bool aPrimaryOnly,
                                                   bool aFromVia ) const
{
    std::vector<FAN_PATH> out;

    visitPaths( aFrom, aTarget, aExit, aTmin, aSFirst, aPrimaryOnly, aFromVia,
                [&]( FAN_PATH& aPath )
                {
                    out.push_back( std::move( aPath ) );
                    return false;
                } );

    return out;
}


bool BRAID_FAN::visitPaths( const VECTOR2D& aFrom, const VECTOR2D& aTarget, const VECTOR2D& aExit,
                            double aTmin, double aSFirst, bool aPrimaryOnly, bool aFromVia,
                            const std::function<bool( FAN_PATH& )>& aVisit ) const
{
    // Each candidate handed over as soon as it is drawn, the next drawn only when the visitor
    // asks for more (a curve costs a cubic sampled and fitted)
    auto give =
            [&]( FAN_PATH&& aPath )
            {
                return aVisit( aPath );
            };

    const VECTOR2D x = aTarget + aExit * aTmin;
    const double   across = ( x - aFrom ).Dot( m_n );
    const double   ahead = ( x - aFrom ).Dot( m_a );
    const double   side = across > 0.0 ? 1.0 : -1.0;
    const VECTOR2D diag = unitOf( m_a + m_n * side );

    // In line with the pad: one straight piece
    if( std::abs( across ) < m_width / 10.0 && ahead > 0.0
        && give( { { aFrom, x, aTarget }, true, 0.0 } ) )
    {
        return true;
    }

    // Curved, out of a via: a track may leave a via any way, so first the round arc to the exit
    // point, leaving the via along the way in mirrored in the chord
    if( curved() && aFromVia && ( x - aFrom ).EuclideanNorm() > 1.0 )
    {
        const VECTOR2D chord = unitOf( x - aFrom );
        const VECTOR2D in = -aExit;
        const VECTOR2D leave = chord * ( 2.0 * chord.Dot( in ) ) - in;

        if( angleOf( leave, in ) < 1e-6 )
        {
            if( give( { { aFrom, x, aTarget }, true, 0.0 } ) )
                return true;
        }
        else
        {
            const std::vector<std::vector<VECTOR2D>> c = DeltaCurves( m_fan, m_minRadius, aFrom,
                                                                      leave, x, in, { 0.0 },
                                                                      { 0.0 } );

            if( !c[0].empty() )
            {
                std::vector<VECTOR2D> pts = c[0];
                pts.push_back( aTarget );

                if( give( { std::move( pts ), true, 0.0 } ) )
                    return true;
            }
        }
    }

    // The staggers: from aSFirst on to where the turn would end right at the exit point (a 45
    // degree diagonal; a curve, at its tightest), then back below aSFirst
    const double        tightest = std::sqrt( 6.0 * std::abs( across ) * m_minRadius );
    const double        late = curved() ? ahead - tightest : ahead - std::abs( across );
    double              step = m_step;
    std::vector<double> staggers;

    if( late > aSFirst && ( late - aSFirst ) / step > MAX_STAGGERS )
        step = ( late - aSFirst ) / MAX_STAGGERS;

    const int count = aPrimaryOnly ? MAX_HOP_STAGGERS : MAX_STAGGERS;

    for( int k = 0; k <= count; k++ )
    {
        const double s = aSFirst + k * step;

        if( k > 0 && s > std::max( late, aSFirst ) + step )
            break;

        staggers.push_back( s );
    }

    for( int k = 1; k <= 4 && aSFirst - k * step >= 0.0; k++ )
        staggers.push_back( aSFirst - k * step );

    for( double s : staggers )
    {
        std::optional<std::vector<VECTOR2D>> p = curved() ? curve( aFrom, s, aTarget, aExit, aTmin )
                                                          : shaped( aFrom, s, diag, aTarget, aExit,
                                                                    aTmin );

        if( p && give( { std::move( *p ), true, s } ) )
            return true;
    }

    // Direct: out of the lane, straight to the exit point, into the pad (curved: the curve
    // with no run out of the lane is that)
    if( !curved() && give( { { aFrom, x, aTarget }, false, 0.0 } ) )
        return true;

    if( aPrimaryOnly )
        return false;

    // Other shapes: straight on until the pad's axis, square across, and back diagonally; and
    // (staircase) out of the lane, then straight to the exit point.  Curved, their corners
    // rounded
    const VECTOR2D square = m_n * side;
    const VECTOR2D back = unitOf( -m_a + m_n * side );

    for( size_t k = 0; k < staggers.size(); k += 2 )
    {
        for( const VECTOR2D& dir : { m_a, square, back } )
        {
            std::optional<std::vector<VECTOR2D>> p = shaped( aFrom, staggers[k], dir, aTarget,
                                                             aExit, aTmin );

            if( p && curved() )
                p = rounded( *p, aTmin );

            if( p && give( { std::move( *p ), false, staggers[k] } ) )
                return true;
        }

        if( !curved()
            && give( { { aFrom, aFrom + m_a * staggers[k], x, aTarget }, false, staggers[k] } ) )
        {
            return true;
        }
    }

    return false;
}


void BRAID_FAN::planDelta( const std::vector<NET_END>& aNets )
{
    m_deltaPaths.clear();

    if( !curved() || !m_fan.m_delta )
        return;

    struct ROW
    {
        size_t   m_index;
        VECTOR2D m_exit;    ///< The exit point, where the pad's run starts.
        VECTOR2D m_in;      ///< The way into the pad.
        double   m_lane;    ///< The lane's offset across the body's end.
        double   m_across;  ///< The exit point's across the row.
        double   m_depth;   ///< And along the way in.
    };

    std::vector<ROW> rows;
    const int        front = m_params.m_frontLayer;

    for( size_t i = 0; i < aNets.size(); i++ )
    {
        const NET_END& net = aNets[i];
        const PAD_END& pad = net.m_pad;

        if( !( net.m_layer == front ? pad.m_onFront : pad.m_onBack ) )
            continue;

        const VECTOR2D p( pad.m_pos );
        const VECTOR2D exit = ExitOf( pad, m_origin - p, m_a );

        ROW row;
        row.m_index = i;
        row.m_exit = p + exit * ( PadExtent( pad, exit ) + m_escape );
        row.m_in = -exit;
        row.m_lane = ( VECTOR2D( net.m_lane ) - m_origin ).Dot( m_n );
        rows.push_back( row );
    }

    if( rows.empty() )
        return;

    // The row: the pads going in the way most of them go in
    size_t best = 0;
    int    bestCount = -1;

    for( size_t i = 0; i < rows.size(); i++ )
    {
        int count = 0;

        for( const ROW& other : rows )
            count += angleOf( rows[i].m_in, other.m_in ) < SAME_EXIT;

        if( count > bestCount )
        {
            best = i;
            bestCount = count;
        }
    }

    const VECTOR2D in = rows[best].m_in;
    const VECTOR2D across = leftOf( in );

    rows.erase( std::remove_if( rows.begin(), rows.end(),
                                [&]( const ROW& aRow )
                                {
                                    return angleOf( aRow.m_in, in ) >= SAME_EXIT;
                                } ),
                rows.end() );

    for( ROW& row : rows )
    {
        row.m_across = ( row.m_exit - m_origin ).Dot( across );
        row.m_depth = ( row.m_exit - m_origin ).Dot( in );
    }

    std::sort( rows.begin(), rows.end(),
               []( const ROW& aA, const ROW& aB ) { return aA.m_lane < aB.m_lane; } );

    // The pads' runs in the lanes' order and a spacing apart, or no delta
    const double spacing = m_width + m_clearance + std::max( 0, m_fan.m_spacingMargin );
    double       mean = 0.0;
    double       nearest = std::numeric_limits<double>::max();

    for( size_t k = 0; k < rows.size(); k++ )
    {
        if( k > 0 && rows[k].m_across - rows[k - 1].m_across < m_width + m_clearance )
            return;

        mean += rows[k].m_across / rows.size();
        nearest = std::min( nearest, rows[k].m_depth );
    }

    // The centre curve ends on the row's line through the nearest exit point, across from the
    // pads' middle; a pad further in runs on straight to its exit point
    const VECTOR2D end = m_origin + across * mean + in * nearest;

    std::vector<double> lanes;
    std::vector<double> pads;

    for( const ROW& row : rows )
    {
        lanes.push_back( row.m_lane );
        pads.push_back( row.m_across - mean );
    }

    std::vector<std::vector<VECTOR2D>> curves = DeltaCurves( m_fan, m_minRadius, m_origin, m_a,
                                                             end, in, lanes, pads );

    // Neighbours a spacing apart all the way (and the margin, where they spread), or no delta
    // for any of them: a net left to its own curve may need the room
    int last = -1;

    for( size_t k = 0; k < curves.size(); k++ )
    {
        if( curves[k].empty() )
            continue;

        if( last >= 0 )
        {
            const double need = std::max( (double) m_width + m_clearance,
                                          std::min( spacing, rows[k].m_lane - rows[last].m_lane ) );

            // Chords of neighbours share their picks: each compared with those a few picks
            // either side (a closer approach elsewhere is caught when the pieces are checked)
            if( polylineGap( curves[last], curves[k], DELTA_GAP_WINDOW ) < need )
                return;
        }

        last = (int) k;
    }

    for( size_t k = 0; k < rows.size(); k++ )
    {
        if( curves[k].empty() )
            continue;

        const NET_END&        net = aNets[rows[k].m_index];
        std::vector<VECTOR2D> pts = curves[k];

        pts.front() = VECTOR2D( net.m_lane );
        pts.push_back( rows[k].m_exit );
        pts.push_back( VECTOR2D( net.m_pad.m_pos ) );
        m_deltaPaths[net.m_net] = std::move( pts );
    }
}


bool BRAID_FAN::geometryClear( const std::vector<PIECE>& aPieces, int aNet ) const
{
    const int    trackGap = m_width + m_clearance;
    const int    viaTrackGap = m_viaRadius + m_width / 2 + m_clearance;
    const int    viaViaGap = KiROUND( std::ceil( ViaPitch() ) );
    const double padTrackGap = m_width / 2.0 + m_clearance;
    const double padViaGap = m_viaRadius + m_clearance;
    const int    front = m_params.m_frontLayer;
    const int    back = m_params.m_backLayer;

    // Nothing further from a piece than this can be too close to it: a box test first, then
    // the distances, segment by segment, only where the boxes come that close
    const int reach = std::max( { trackGap, viaTrackGap, viaViaGap } ) + 1;

    auto boxOf =
            []( const SEG& aSeg )
            {
                return BOX2I( VECTOR2I( std::min( aSeg.A.x, aSeg.B.x ), std::min( aSeg.A.y, aSeg.B.y ) ),
                              VECTOR2I( std::abs( aSeg.B.x - aSeg.A.x ),
                                        std::abs( aSeg.B.y - aSeg.A.y ) ) );
            };

    auto near =
            []( const BOX2I& aA, const BOX2I& aB, int aGap )
            {
                return aA.GetLeft() - aGap <= aB.GetRight() && aB.GetLeft() - aGap <= aA.GetRight()
                       && aA.GetTop() - aGap <= aB.GetBottom()
                       && aB.GetTop() - aGap <= aA.GetBottom();
            };

    BOX2I pieceBox;

    auto hitsCopper =
            [&]( const COPPER& aCopper, const PIECE& aPiece ) -> bool
            {
                const bool  copperVia = aCopper.m_layer < 0;

                // The net's own copper is no obstacle, but for two of its vias: their holes
                // keep apart (a peel's hop beside its own body's via)
                if( aCopper.m_net == aNet
                    && !( copperVia && aPiece.m_kind == BRAID_BUNDLE::PIECE_KIND::VIA ) )
                {
                    return false;
                }

                // ... and the one via standing where it is kept for
                if( aCopper.m_net == aNet && aCopper.m_seg.A == aPiece.m_pos )
                    return false;

                const BOX2I copperBox = boxOf( aCopper.m_seg );

                // (A body chord its arcs bow past: that much further)
                const int bow = aCopper.m_bow;

                if( !near( copperBox, pieceBox, reach + bow ) )
                    return false;

                if( aPiece.m_kind == BRAID_BUNDLE::PIECE_KIND::VIA )
                {
                    const int d = aCopper.m_seg.Distance( aPiece.m_pos );
                    return d < ( copperVia ? viaViaGap : viaTrackGap + bow );
                }

                if( !copperVia && aCopper.m_layer != aPiece.m_layer )
                    return false;

                const SHAPE_LINE_CHAIN& line = aPiece.m_line;

                for( int k = 0; k < line.SegmentCount(); k++ )
                {
                    const SEG seg = line.CSegment( k );

                    if( !near( boxOf( seg ), copperBox, reach + bow ) )
                        continue;

                    if( copperVia ? seg.Distance( aCopper.m_seg.A ) < viaTrackGap
                                  : seg.Distance( aCopper.m_seg ) < trackGap + bow )
                    {
                        return true;
                    }
                }

                return false;
            };

    auto hitsPad =
            [&]( const PAD_END& aPad, const PIECE& aPiece ) -> bool
            {
                if( aPad.m_net == aNet )
                    return false;

                if( aPiece.m_kind == BRAID_BUNDLE::PIECE_KIND::VIA )
                {
                    return ( aPad.m_onFront || aPad.m_onBack || aPad.m_ownLayer >= 0 )
                           && PadDistance( aPad, SEG( aPiece.m_pos, aPiece.m_pos ) ) < padViaGap;
                }

                const bool on = ( aPiece.m_layer == front && aPad.m_onFront )
                                || ( aPiece.m_layer == back && aPad.m_onBack )
                                || ( aPad.m_ownLayer >= 0 && aPiece.m_layer == aPad.m_ownLayer );

                if( !on )
                    return false;

                // The pad's copper lies within its half diagonal of its centre
                const int   padReach = KiROUND( std::hypot( aPad.m_size.x, aPad.m_size.y ) / 2.0
                                                + padTrackGap ) + 1;
                const BOX2I padBox( aPad.m_pos, VECTOR2I( 0, 0 ) );

                if( !near( padBox, pieceBox, padReach ) )
                    return false;

                for( int k = 0; k < aPiece.m_line.SegmentCount(); k++ )
                {
                    const SEG seg = aPiece.m_line.CSegment( k );

                    if( near( boxOf( seg ), padBox, padReach )
                        && PadDistance( aPad, seg ) < padTrackGap )
                    {
                        return true;
                    }
                }

                return false;
            };

    for( const PIECE& piece : aPieces )
    {
        pieceBox = piece.m_kind == BRAID_BUNDLE::PIECE_KIND::VIA ? BOX2I( piece.m_pos, VECTOR2I( 0, 0 ) )
                                                                 : piece.m_line.BBox();

        if( m_region )
        {
            if( piece.m_kind == BRAID_BUNDLE::PIECE_KIND::VIA )
            {
                if( !m_region->Contains( piece.m_pos ) )
                    return false;
            }
            else
            {
                for( int k = 0; k < piece.m_line.PointCount(); k++ )
                {
                    if( !m_region->Contains( piece.m_line.CPoint( k ) ) )
                        return false;
                }
            }
        }

        for( const PAD_END& pad : m_pads )
        {
            if( hitsPad( pad, piece ) )
                return false;
        }

        for( const COPPER& c : m_copper )
        {
            if( hitsCopper( c, piece ) )
                return false;
        }

        for( const COPPER& c : m_reserved )
        {
            if( hitsCopper( c, piece ) )
                return false;
        }

        for( const LAID& placed : m_placed )
        {
            if( placed.m_net == aNet )
                continue;

            for( const PIECE& other : placed.m_pieces )
            {
                if( other.m_kind == BRAID_BUNDLE::PIECE_KIND::VIA )
                {
                    if( hitsCopper( { placed.m_net, -1, SEG( other.m_pos, other.m_pos ) }, piece ) )
                        return false;

                    continue;
                }

                for( int k = 0; k < other.m_line.SegmentCount(); k++ )
                {
                    if( hitsCopper( { placed.m_net, other.m_layer, other.m_line.CSegment( k ) },
                                    piece ) )
                    {
                        return false;
                    }
                }
            }
        }
    }

    return true;
}


bool BRAID_FAN::trackClear( const SEG& aSeg, int aLayer, int aNet )
{
    const auto& probe = m_params.m_fanTrackBlocked ? m_params.m_fanTrackBlocked
                                                   : m_params.m_trackBlocked;

    if( !probe || aSeg.A == aSeg.B )
        return true;

    m_probes++;
    return !probe( aSeg, aLayer, aNet );
}


bool BRAID_FAN::viaClear( const VECTOR2I& aPos, int aNet )
{
    const auto& probe = m_params.m_fanViaBlocked ? m_params.m_fanViaBlocked
                                                 : m_params.m_viaBlocked;

    if( !probe )
        return true;

    m_probes++;
    return !probe( aPos, aNet );
}


bool BRAID_FAN::clear( const std::vector<PIECE>& aPieces, int aNet )
{
    if( !geometryClear( aPieces, aNet ) )
        return false;

    for( const PIECE& piece : aPieces )
    {
        if( piece.m_kind == BRAID_BUNDLE::PIECE_KIND::VIA )
        {
            if( !viaClear( piece.m_pos, aNet ) )
                return false;

            continue;
        }

        for( int k = 0; k < piece.m_line.SegmentCount(); k++ )
        {
            if( !trackClear( piece.m_line.CSegment( k ), piece.m_layer, aNet ) )
                return false;
        }
    }

    return true;
}


double BRAID_FAN::ViaPitch() const
{
    double pitch = 2.0 * m_viaRadius + m_clearance;

    if( m_params.m_holeClearance > 0 && m_params.m_viaDrill > 0 )
        pitch = std::max( pitch, (double) m_params.m_viaDrill + m_params.m_holeClearance );

    return pitch;
}


int BRAID_FAN::viaLayerOf( const NET_END& aNet ) const
{
    const int front = m_params.m_frontLayer;
    const int back = m_params.m_backLayer;
    const int other = aNet.m_layer == front ? back : front;

    if( other == front ? aNet.m_pad.m_onFront : aNet.m_pad.m_onBack )
        return other;

    return aNet.m_pad.m_ownLayer;
}


bool BRAID_FAN::viaSpotClear( const VECTOR2D& aPos, const NET_END& aNet )
{
    const VECTOR2I g = grid( aPos );

    // Not on its own pad, unless the board takes vias in pads
    if( !m_fan.m_viaInPad && PadDistance( aNet.m_pad, SEG( g, g ) ) < m_viaRadius )
        return false;

    PIECE via;
    via.m_kind = BRAID_BUNDLE::PIECE_KIND::VIA;
    via.m_pos = g;
    via.m_fan = true;

    return geometryClear( { via }, aNet.m_net ) && viaClear( g, aNet.m_net );
}


std::vector<BRAID_FAN::PIECE> BRAID_FAN::viaIntoPad( const VECTOR2D& aVia, int aLayer,
                                                     const NET_END& aNet )
{
    const PAD_END& pad = aNet.m_pad;
    const VECTOR2D p( pad.m_pos );
    const VECTOR2D exit = ExitOf( pad, m_origin - p, m_a );
    const double   tmin = PadExtent( pad, exit ) + m_escape;

    PIECE via;
    via.m_kind = BRAID_BUNDLE::PIECE_KIND::VIA;
    via.m_pos = grid( aVia );
    via.m_fan = true;

    // A via in the pad needs no track
    if( via.m_pos == pad.m_pos )
        return clear( { via }, aNet.m_net ) ? std::vector<PIECE>{ via } : std::vector<PIECE>{};

    // The short straight neck of a dog-bone first
    if( std::optional<PIECE> neck = track( { aVia, p }, aLayer ) )
    {
        if( clear( { via, *neck }, aNet.m_net ) )
            return { via, *neck };
    }

    std::vector<PIECE> out;

    visitPaths( aVia, p, exit, tmin, 0.0, true, true,
                [&]( FAN_PATH& c )
                {
                    std::optional<PIECE> in = track( c.m_pts, aLayer );

                    if( !in || !clear( { via, *in }, aNet.m_net ) )
                        return false;

                    out = { via, *in };
                    return true;
                } );

    return out;
}


std::vector<VECTOR2D> BRAID_FAN::EscapeSpots( const PAD_END& aPad ) const
{
    std::vector<VECTOR2D> out;
    const VECTOR2D        p( aPad.m_pos );
    const VECTOR2D        exit = ExitOf( aPad, m_origin - p, m_a );

    auto add =
            [&]( const VECTOR2D& aSpot )
            {
                for( const VECTOR2D& s : out )
                {
                    if( ( s - aSpot ).EuclideanNorm() < 1.0 )
                        return;
                }

                out.push_back( aSpot );
            };

    // Along the pad's way out first, as a hop's via near its pad always went
    for( int k = 0; k < MAX_VIA_SPOTS; k++ )
        add( p + exit * ( PadExtent( aPad, exit ) + m_viaRadius + m_clearance + k * m_step * 2 ) );

    // Around the pad: along its axes and between them (the dog-bone, a via in the gap between
    // four pads of a field), toward the body first; a short neck from the pad, then a clearance
    if( m_fan.m_escapeSpots > 0 && !m_exitLineOnly )
    {
        const VECTOR2D        u = axisOf( aPad );
        const VECTOR2D        v( -u.y, u.x );
        std::vector<VECTOR2D> dirs = { u, -u, v, -v, unitOf( u + v ), unitOf( u - v ),
                                       unitOf( -u + v ), unitOf( -u - v ) };

        std::stable_sort( dirs.begin(), dirs.end(),
                          [&]( const VECTOR2D& aA, const VECTOR2D& aB )
                          {
                              return aA.Dot( -m_a ) > aB.Dot( -m_a ) + 1e-9;
                          } );

        dirs.resize( std::min( dirs.size(), (size_t) m_fan.m_escapeSpots ) );

        for( double extra : { m_width / 2.0, (double) m_clearance } )
        {
            for( const VECTOR2D& d : dirs )
                add( p + d * ( PadExtent( aPad, d ) + m_viaRadius + extra ) );
        }
    }

    if( m_fan.m_viaInPad && !m_exitLineOnly )
        add( p );

    return out;
}


std::map<int, std::vector<VECTOR2D>> BRAID_FAN::PlanVias( const std::vector<NET_END>& aNets )
{
    m_viaSpots.clear();
    m_viaReserved.clear();
    m_viaDelta.clear();
    m_viaFanRows = 0;
    m_viaFanFits = 0;

    struct NEED
    {
        size_t m_index;
        double m_lane;     ///< Its lane's offset across the end.
        double m_across;   ///< Its pad's.
        double m_face;     ///< How far ahead its pad's face toward the body is.
        int    m_layer;    ///< The layer it reaches its pad on from the via.
    };

    // Escape vias (m_escapeNets): the nets whose pads are on the layer they arrive on but no
    // way in on it, their vias near their pads, reached on the other layer, left on theirs;
    // planned around what the other nets have (m_placed)
    auto needsVia =
            [&]( const NET_END& aNet )
            {
                if( m_escapeNets )
                    return m_escapeNets->count( aNet.m_net ) > 0;

                const bool onIt = aNet.m_layer == m_params.m_frontLayer ? aNet.m_pad.m_onFront
                                                                        : aNet.m_pad.m_onBack;
                return !onIt && viaLayerOf( aNet ) >= 0;
            };

    // The rows run along the pads' row (their centres' principal axis) when they are one, the
    // depth toward them from the body; else across the body's end
    VECTOR2D in = m_a;
    VECTOR2D along = m_n;
    {
        std::vector<VECTOR2D> centres;
        VECTOR2D              mean( 0, 0 );

        for( const NET_END& net : aNets )
        {
            if( needsVia( net ) )
                centres.emplace_back( net.m_pad.m_pos );
        }

        for( const VECTOR2D& c : centres )
            mean += c / (double) centres.size();

        double sxx = 0.0, syy = 0.0, sxy = 0.0;

        for( const VECTOR2D& c : centres )
        {
            sxx += ( c.x - mean.x ) * ( c.x - mean.x );
            syy += ( c.y - mean.y ) * ( c.y - mean.y );
            sxy += ( c.x - mean.x ) * ( c.y - mean.y );
        }

        const double   theta = 0.5 * std::atan2( 2.0 * sxy, sxx - syy );
        const VECTOR2D axis( std::cos( theta ), std::sin( theta ) );
        const VECTOR2D normal( -axis.y, axis.x );
        double         spread = 0.0, thick = 0.0;

        for( const VECTOR2D& c : centres )
        {
            spread = std::max( spread, std::abs( ( c - mean ).Dot( axis ) ) );
            thick = std::max( thick, std::abs( ( c - mean ).Dot( normal ) ) );
        }

        // A row (not a field), facing the body more than sideways
        if( centres.size() >= 2 && thick < 0.25 * spread
            && std::abs( normal.Dot( m_a ) ) > std::cos( M_PI / 3.0 ) )
        {
            in = normal.Dot( m_a ) > 0.0 ? normal : -normal;
            along = VECTOR2D( -in.y, in.x );
        }
    }

    std::vector<NEED> needs;
    double            laneDepth = 0.0;

    for( size_t i = 0; i < aNets.size(); i++ )
    {
        const NET_END& net = aNets[i];
        const PAD_END& pad = net.m_pad;

        laneDepth = std::max( laneDepth, ( VECTOR2D( net.m_lane ) - m_origin ).Dot( in ) );

        if( !needsVia( net ) )
            continue;

        const VECTOR2D p( pad.m_pos );

        needs.push_back( { i, ( VECTOR2D( net.m_lane ) - m_origin ).Dot( along ),
                           ( p - m_origin ).Dot( along ),
                           ( p - m_origin ).Dot( in ) - PadExtent( pad, in ),
                           m_escapeNets ? net.m_layer : viaLayerOf( net ) } );
    }

    if( needs.empty() )
        return m_viaSpots;

    // Every net's stubs kept free while the vias are planned, as they will be while they are
    // placed: a via or a track into a pad must leave the other pads' ways out open.  Escaping,
    // the others are placed: their copper stays, the escaping nets' stubs are kept
    m_reserved.clear();

    if( !m_escapeNets )
        m_placed.clear();

    for( const NET_END& net : aNets )
    {
        if( m_escapeNets && !m_escapeNets->count( net.m_net ) )
            continue;

        for( const COPPER& c : stubsOf( net ) )
            m_reserved.push_back( c );
    }

    // Without the via fan each net's via is found on its own, around its pad
    if( !m_fan.m_viaFan )
    {
        for( const NEED& need : needs )
            m_viaSpots[aNets[need.m_index].m_net] = EscapeSpots( aNets[need.m_index].m_pad );

        return m_viaSpots;
    }

    // In lane order: the tracks from the lanes to the vias run side by side, uncrossed
    std::stable_sort( needs.begin(), needs.end(),
                      []( const NEED& aA, const NEED& aB )
                      {
                          return aA.m_lane < aB.m_lane;
                      } );

    const int    margin = std::max( 0, m_fan.m_viaFanMargin ) + VIA_FAN_SLACK;
    const double viaPitch = ViaPitch() + margin;
    const double channel = std::max( viaPitch, 2.0 * m_viaRadius + 2.0 * m_clearance + m_width
                                                       + margin );

    // As near the pads as a via's clearance from their faces, never among the lanes' ends
    double face = std::numeric_limits<double>::max();

    for( const NEED& need : needs )
        face = std::min( face, need.m_face );

    // Beyond the stubs kept out of the lanes' ends
    const double nearest = laneDepth + m_width + m_clearance + m_viaRadius + m_width / 2.0
                           + m_clearance;
    // Dive vias (m_diving): out of the lanes, as near the body as they fit, toward the pads
    // only as far as two rows and their curves need
    const double base = std::max( nearest, face - m_viaRadius - m_clearance - margin );

    struct PATTERN
    {
        int                                m_rows;
        double                             m_shallow;   ///< The row nearest the body.
        std::vector<VECTOR2D>              m_spots;
        std::vector<int>                   m_fit;   ///< Per net: the via fits (1), a clean way
                                                    ///< on into its pad (1), the delta to it (1).
        std::vector<std::vector<VECTOR2D>> m_delta;
        int                                m_score = 0;
    };

    // The lanes open toward the vias as one delta (as toward a row of pads): every net's curve
    // an offset of one centre curve ending on the row nearest the body, a net of a further row
    // running on straight between that row's vias to its own.  Neighbours a spacing apart, or
    // the further one has none.
    auto deltaOf =
            [&]( PATTERN& aPattern )
            {
                aPattern.m_delta.assign( needs.size(), {} );

                if( !curved() || !m_fan.m_delta || ( m_escapeNets && !m_diving ) )
                    return;

                double mean = 0.0;

                for( const VECTOR2D& spot : aPattern.m_spots )
                    mean += ( spot - m_origin ).Dot( along ) / aPattern.m_spots.size();

                std::vector<double> lanes;
                std::vector<double> offsets;

                for( size_t i = 0; i < needs.size(); i++ )
                {
                    lanes.push_back( ( VECTOR2D( aNets[needs[i].m_index].m_lane ) - m_origin )
                                             .Dot( m_n ) );
                    offsets.push_back( ( aPattern.m_spots[i] - m_origin ).Dot( along ) - mean );
                }

                // The curves end spread a via's clearance before the nearest row, and run on
                // straight from there: a via beside a neighbour still spreading would be too
                // near it
                const double   lead = m_viaRadius + m_width / 2.0 + m_clearance;
                const VECTOR2D end = m_origin + in * ( aPattern.m_shallow - lead ) + along * mean;
                std::vector<std::vector<VECTOR2D>> curves = DeltaCurves( m_fan, m_minRadius,
                                                                         m_origin, m_a, end, in,
                                                                         lanes, offsets );
                int last = -1;

                for( size_t i = 0; i < needs.size(); i++ )
                {
                    if( curves[i].empty() )
                        continue;

                    std::vector<VECTOR2D> pts = curves[i];

                    pts.front() = VECTOR2D( aNets[needs[i].m_index].m_lane );

                    if( ( pts.back() - aPattern.m_spots[i] ).EuclideanNorm() > 1.0 )
                        pts.push_back( aPattern.m_spots[i] );
                    else
                        pts.back() = aPattern.m_spots[i];

                    if( last >= 0
                        && polylineGap( aPattern.m_delta[last], pts, DELTA_GAP_WINDOW )
                                   < m_width + m_clearance )
                    {
                        continue;
                    }

                    aPattern.m_delta[i] = std::move( pts );
                    last = (int) i;
                }
            };

    std::vector<PATTERN>                     patterns;
    const int                                maxRows = std::clamp( m_fan.m_viaFanRows, 1, 4 );
    const bool                               intoPads = !m_diving;

    // The rest of a pattern's score: from each via a clean way on into its pad, past the
    // pattern's other vias, and the delta to it
    auto evaluate =
            [&]( PATTERN& pattern )
            {
                // And from each via a clean way on into its pad, past the pattern's other vias
                const size_t kept = m_reserved.size();

                for( size_t i = 0; i < needs.size(); i++ )
                {
                    if( pattern.m_fit[i] > 0 )
                    {
                        const VECTOR2I v = grid( pattern.m_spots[i] );
                        m_reserved.push_back( { aNets[needs[i].m_index].m_net, -1, SEG( v, v ) } );
                    }
                }

                for( size_t i = 0; i < needs.size() && intoPads; i++ )
                {
                    if( pattern.m_fit[i] > 0
                        && !viaIntoPad( pattern.m_spots[i], needs[i].m_layer,
                                        aNets[needs[i].m_index] ).empty() )
                    {
                        pattern.m_fit[i]++;
                        pattern.m_score++;
                    }
                }

                m_reserved.resize( kept );

                deltaOf( pattern );

                for( size_t i = 0; i < needs.size(); i++ )
                {
                    if( pattern.m_fit[i] == 0 || pattern.m_delta[i].empty() )
                        continue;

                    // Diving, the curve must come clean too: it is all there is to it
                    if( m_diving )
                    {
                        std::optional<PIECE> curve = track( pattern.m_delta[i],
                                                            aNets[needs[i].m_index].m_layer );

                        if( !curve || !clear( { *curve }, aNets[needs[i].m_index].m_net ) )
                        {
                            pattern.m_delta[i].clear();
                            continue;
                        }
                    }

                    pattern.m_fit[i]++;
                    pattern.m_score++;
                }
            };

    for( int rows = 1; rows <= maxRows; rows++ )
    {
        // One row: a via pitch apart.  More: neighbours half a channel apart across, so that
        // a track runs straight between two vias of a row it passes, and the rows far enough
        // apart that neighbours in two rows keep the via pitch
        const double gap = rows == 1 ? viaPitch : channel / 2.0;
        const double rise = rows == 1 ? 0.0 : std::max( std::sqrt( std::max( 0.0, viaPitch * viaPitch
                                                                                    - gap * gap ) ),
                                                        viaPitch / 2.0 );
        const double room = std::max( 0.0, base - ( rows - 1 ) * rise - nearest );
        const int    shifts = std::max( 0, m_fan.m_viaFanShifts );
        double       step = rows == 1 ? viaPitch / 2.0 : rise;

        if( shifts > 0 && room / step > shifts )
            step = room / shifts;

        for( int shift = 0; shift <= shifts; shift++ )
        {
            // Diving, from the lanes' ends on toward the pads; else from the pads back
            const double first = m_diving ? nearest + ( rows - 1 ) * rise + shift * step
                                          : base - shift * step;

            if( m_diving && first > face - m_viaRadius - m_clearance )
                break;

            if( !m_diving && shift > 0 && first - ( rows - 1 ) * rise < nearest - 1.0 )
                break;

            // Each via between its lane and its pad's column as far as the rows are between
            // the body and the pads: in line with the lanes near the body, the pads near them
            std::vector<double> targets;

            for( const NEED& need : needs )
            {
                const double depth = first - ( rows - 1 ) * rise / 2.0;
                const double f = need.m_face > nearest
                                         ? std::clamp( ( depth - nearest ) / ( need.m_face - nearest ),
                                                       0.0, 1.0 )
                                         : 1.0;

                targets.push_back( need.m_lane + ( need.m_across - need.m_lane ) * f );
            }

            const std::vector<double> across = spreadApart( targets, gap );

            for( int phase = 0; phase < rows; phase++ )
            {
                PATTERN pattern;
                pattern.m_rows = rows;
                pattern.m_shallow = first - ( rows - 1 ) * rise;

                for( size_t i = 0; i < needs.size(); i++ )
                {
                    const NET_END& net = aNets[needs[i].m_index];
                    const int      row = (int) ( ( i + phase ) % rows );
                    const VECTOR2D spot = m_origin + in * ( first - row * rise )
                                          + along * across[i];
                    const int      fit = viaSpotClear( spot, net ) ? 1 : 0;

                    pattern.m_spots.push_back( spot );
                    pattern.m_fit.push_back( fit );
                    pattern.m_score += fit;
                }

                patterns.push_back( std::move( pattern ) );
            }
        }
    }

    // No room for any pattern (diving, the pads closer than a row): no spots
    if( patterns.empty() )
    {
        m_reserved.clear();
        return m_viaSpots;
    }

    // The patterns where most vias fit (fewer rows and nearer the pads first, as made) are
    // scored further, at most m_viaFanCandidates of them: their tracks cost more to check
    {
        std::vector<size_t> byVias( patterns.size() );

        for( size_t k = 0; k < byVias.size(); k++ )
            byVias[k] = k;

        std::stable_sort( byVias.begin(), byVias.end(),
                          [&]( size_t aA, size_t aB )
                          {
                              return patterns[aA].m_score > patterns[aB].m_score;
                          } );

        const size_t most = (size_t) std::max( 1, m_fan.m_viaFanCandidates );

        for( size_t k = 0; k < byVias.size(); k++ )
        {
            if( k < most && patterns[byVias[k]].m_score > 0 )
                evaluate( patterns[byVias[k]] );
            else
                patterns[byVias[k]].m_delta.assign( needs.size(), {} );
        }
    }

    // The best: the most vias that fit, fewer rows and nearer the pads (made first) on a tie
    size_t best = 0;

    for( size_t k = 1; k < patterns.size(); k++ )
    {
        if( patterns[k].m_score > patterns[best].m_score )
            best = k;
    }

    std::vector<size_t> order( patterns.size() );

    for( size_t k = 0; k < order.size(); k++ )
        order[k] = k;

    std::stable_sort( order.begin(), order.end(),
                      [&]( size_t aA, size_t aB )
                      {
                          return patterns[aA].m_score > patterns[aB].m_score;
                      } );

    m_viaFanRows = patterns[best].m_rows;

    for( int fit : patterns[best].m_fit )
        m_viaFanFits += fit > 0;

    // Per net: the best pattern's spot, the other patterns' where they fit, then the escape
    // spots around its pad
    constexpr size_t MAX_PATTERN_SPOTS = 4;

    for( size_t i = 0; i < needs.size(); i++ )
    {
        const NET_END&         net = aNets[needs[i].m_index];
        std::vector<VECTOR2D>& spots = m_viaSpots[net.m_net];

        auto add =
                [&]( const VECTOR2D& aSpot )
                {
                    for( const VECTOR2D& s : spots )
                    {
                        if( ( s - aSpot ).EuclideanNorm() < m_viaRadius )
                            return;
                    }

                    spots.push_back( aSpot );
                };

        spots.push_back( patterns[best].m_spots[i] );

        if( patterns[best].m_fit[i] >= 2 )
            m_viaReserved.insert( net.m_net );

        if( !patterns[best].m_delta[i].empty() )
            m_viaDelta[net.m_net] = patterns[best].m_delta[i];

        for( size_t k : order )
        {
            if( spots.size() >= MAX_PATTERN_SPOTS )
                break;

            if( patterns[k].m_fit[i] > 0 )
                add( patterns[k].m_spots[i] );
        }

        if( !m_diving )
        {
            for( const VECTOR2D& spot : EscapeSpots( net.m_pad ) )
                add( spot );
        }
    }

    return m_viaSpots;
}


BRAID_FAN::RESULT BRAID_FAN::place( const NET_END& aNet, double& aStagger )
{
    RESULT result;
    result.m_net = aNet.m_net;

    const PAD_END& pad = aNet.m_pad;
    const VECTOR2D lane( aNet.m_lane );
    const VECTOR2D p( pad.m_pos );
    const VECTOR2D exit = ExitOf( pad, m_origin - p, m_a );
    const double   tmin = PadExtent( pad, exit ) + m_escape;
    const int      front = m_params.m_frontLayer;
    const int      back = m_params.m_backLayer;
    const int      on = aNet.m_layer;
    const int      other = on == front ? back : front;

    auto padOn =
            [&]( int aLayer )
            {
                return aLayer == front ? pad.m_onFront : pad.m_onBack;
            };

    auto via =
            [&]( const VECTOR2D& aPos )
            {
                PIECE piece;
                piece.m_kind = BRAID_BUNDLE::PIECE_KIND::VIA;
                piece.m_pos = grid( aPos );
                piece.m_fan = true;
                return piece;
            };

    auto accept =
            [&]( std::vector<PIECE> aPieces, FAN_HOW aHow )
            {
                result.m_how = aHow;
                result.m_pieces = std::move( aPieces );
                return result;
            };

    // On the layer it arrives on: the 45 degree construction first, its stagger the smallest
    // from the last net's on that comes clean; then the other shapes
    // A pad far beyond the fan's reach: the construction at the stagger and the direct piece,
    // nothing more
    const bool far = ( p - lane ).EuclideanNorm() > m_reach;

    // Curved: the delta's curve first, when it has one for this net.  Escaping (Build()), the
    // net found no way on its layer already: through the other layer only
    if( padOn( on ) && !m_escaping )
    {
        auto it = m_deltaPaths.find( aNet.m_net );

        if( it != m_deltaPaths.end() )
        {
            std::optional<PIECE> piece = track( it->second, on );

            if( piece && clear( { *piece }, aNet.m_net ) )
                return accept( { *piece }, FAN_HOW::STRAIGHT );
        }
    }

    if( padOn( on ) && !m_escaping )
    {
        int  tried = 0;
        bool done = visitPaths( lane, p, exit, tmin, aStagger, far, false,
                                [&]( FAN_PATH& c )
                                {
                                    if( far && c.m_primary && tried++ > 0 )
                                        return false;

                                    std::optional<PIECE> piece = track( c.m_pts, on );

                                    if( !piece || !clear( { *piece }, aNet.m_net ) )
                                        return false;

                                    if( c.m_primary )
                                    {
                                        aStagger = std::max( aStagger, c.m_stagger );
                                        accept( { *piece }, FAN_HOW::STRAIGHT );
                                    }
                                    else
                                    {
                                        accept( { *piece }, FAN_HOW::SHAPED );
                                    }

                                    return true;
                                } );

        if( done )
            return result;
    }

    if( far )
        return result;

    // A hop through the other layer
    const double viaStep = 2.0 * m_viaRadius + m_clearance;
    const int    viaLayer = viaLayerOf( aNet );

    // The pad off this layer: along it to a via, then into the pad on the pad's layer.  The via
    // fan's spots first (PlanVias()), then the escape spots around the pad
    auto viaNearPad =
            [&]() -> bool
    {
        // (A pad on this layer too only when the net must hop: its pair's other net did)
        if( viaLayer < 0 || ( padOn( on ) && !m_escaping ) )
            return false;

        auto                  it = m_viaSpots.find( aNet.m_net );
        std::vector<VECTOR2D> spots = it != m_viaSpots.end() ? it->second : EscapeSpots( pad );

        // (trial 2, finding 3) The via fan's planned spots first, then the pad's own escape
        // spots: a via fan whose spots are taken leaves the net no worse than without it
        if( it != m_viaSpots.end() )
        {
            for( const VECTOR2D& spot : EscapeSpots( pad ) )
            {
                bool seen = false;

                for( const VECTOR2D& s : spots )
                    seen |= ( s - spot ).EuclideanNorm() < 1.0;

                if( !seen )
                    spots.push_back( spot );
            }
        }

        for( const VECTOR2D& v : spots )
        {
            if( !viaSpotClear( v, aNet ) )
                continue;

            const std::vector<PIECE> in = viaIntoPad( v, viaLayer, aNet );

            if( in.empty() )
                continue;

            // The via fan's delta to its planned via first
            if( auto delta = m_viaDelta.find( aNet.m_net );
                delta != m_viaDelta.end() && ( delta->second.back() - v ).EuclideanNorm() < 1.0 )
            {
                if( std::optional<PIECE> near = track( delta->second, on ) )
                {
                    std::vector<PIECE> pieces = { *near };
                    pieces.insert( pieces.end(), in.begin(), in.end() );

                    if( clear( pieces, aNet.m_net ) )
                    {
                        accept( std::move( pieces ), FAN_HOW::HOP );
                        return true;
                    }
                }
            }

            // Arriving straight on, out of the body; else along the way to it
            const VECTOR2D toward = unitOf( v - lane );

            for( const VECTOR2D& arrive : { m_a, toward } )
            {
                bool done = visitPaths( lane, v, -arrive, 0.0, aStagger, true, false,
                                        [&]( FAN_PATH& c )
                                        {
                                            std::optional<PIECE> near = track( c.m_pts, on );

                                            if( !near )
                                                return false;

                                            std::vector<PIECE> pieces = { *near };
                                            pieces.insert( pieces.end(), in.begin(), in.end() );

                                            if( !clear( pieces, aNet.m_net ) )
                                                return false;

                                            if( c.m_primary )
                                                aStagger = std::max( aStagger, c.m_stagger );

                                            accept( std::move( pieces ), FAN_HOW::HOP );
                                            return true;
                                        } );

                if( done )
                    return true;

                if( angleOf( toward, m_a ) < 1e-3 )
                    break;
            }
        }

        return false;
    };

    if( !m_hopsFirst && viaNearPad() )
        return result;

    // Out of the lane by a via, along the other layer: onto the pad when it is there, else up
    // by a via beside it (along its way out, then the escape spots around it)
    std::vector<VECTOR2D> upSpots;

    // Only for a pad on this layer alone: one on the other layer too is reached there
    if( padOn( on ) && viaLayer < 0 )
    {
        // The escape pass's spots (Build()) when it planned them, else along the pad's way
        // out only, as before: the spots around the pad cost, and the escape pass has them
        auto                        planned = m_upSpots.find( aNet.m_net );
        const bool                  own = planned != m_upSpots.end();
        const std::vector<VECTOR2D> spots = own ? planned->second : EscapeSpots( pad );
        const size_t                most = MAX_VIA_SPOTS / 2;

        // Escaping again (Build()), the spots along the pad's way out were tried already:
        // around it only
        const size_t first = m_escaping && !own ? (size_t) MAX_VIA_SPOTS : 0;

        for( size_t k = first; k < spots.size() && upSpots.size() < most; k++ )
        {
            if( ( own || k < most || m_escaping ) && viaSpotClear( spots[k], aNet ) )
                upSpots.push_back( spots[k] );
        }
    }

    // Where it dives: the planned dive vias first (a via fan out of the lanes, each reached by
    // its curve), then straight out of its lane
    std::vector<std::pair<VECTOR2D, std::optional<PIECE>>> dives;

    if( auto planned = m_diveSpots.find( aNet.m_net ); planned != m_diveSpots.end() && padOn( on ) )
    {
        auto delta = m_diveDelta.find( aNet.m_net );

        for( const VECTOR2D& q : planned->second )
        {
            if( delta != m_diveDelta.end() && ( delta->second.back() - q ).EuclideanNorm() < 1.0 )
            {
                if( std::optional<PIECE> curve = track( delta->second, on ) )
                    dives.emplace_back( q, curve );
            }
        }
    }

    // Escaping again (Build()), half as many: the nearest were tried already
    for( int j = 0; j < ( m_escaping ? MAX_VIA_SPOTS / 2 : MAX_VIA_SPOTS ); j++ )
    {
        const VECTOR2D q = lane + m_a * ( std::max( 0.0, aStagger ) + j * viaStep / 2.0 );
        dives.emplace_back( q, track( { lane, q }, on ) );
    }

    for( const auto& [q, out] : dives )
    {

        if( viaLayer >= 0 )
        {
            bool done = visitPaths( q, p, exit, tmin, 0.0, true, true,
                                    [&]( FAN_PATH& c )
                                    {
                                        std::optional<PIECE> run = track( c.m_pts, viaLayer );

                                        if( !run )
                                            return false;

                                        std::vector<PIECE> pieces;

                                        if( out )
                                            pieces.push_back( *out );

                                        pieces.push_back( via( q ) );
                                        pieces.push_back( *run );

                                        if( !clear( pieces, aNet.m_net ) )
                                            return false;

                                        accept( std::move( pieces ), FAN_HOW::HOP );
                                        return true;
                                    } );

            if( done )
                return result;
        }

        if( padOn( on ) && viaLayer < 0 )
        {
            for( const VECTOR2D& v : upSpots )
            {
                bool done = visitPaths( q, v, exit, 0.0, 0.0, true, true,
                                        [&]( FAN_PATH& c )
                                        {
                                            std::optional<PIECE> run = track( c.m_pts, other );
                                            std::optional<PIECE> in = track( { v, p }, on );

                                            if( !run || !in )
                                                return false;

                                            std::vector<PIECE> pieces;

                                            if( out )
                                                pieces.push_back( *out );

                                            pieces.push_back( via( q ) );
                                            pieces.push_back( *run );
                                            pieces.push_back( via( v ) );
                                            pieces.push_back( *in );

                                            if( !clear( pieces, aNet.m_net ) )
                                                return false;

                                            accept( std::move( pieces ), FAN_HOW::HOP );
                                            return true;
                                        } );

                if( done )
                    return result;
            }
        }
    }

    if( m_hopsFirst && viaNearPad() )
        return result;

    // Walked around what is in the way, on the layer it arrives on
    if( padOn( on ) && m_params.m_fanWalk && m_fan.m_walk && m_walks < MAX_WALKS && !m_escaping )
    {
        m_walks++;

        // From the construction as it would be, else straight to the exit point
        std::vector<VECTOR2D> initial = { lane, p + exit * tmin, p };

        visitPaths( lane, p, exit, tmin, std::max( 0.0, aStagger ), true, false,
                    [&]( FAN_PATH& c )
                    {
                        if( !c.m_primary )
                            return false;

                        initial = c.m_pts;
                        return true;
                    } );

        std::optional<PIECE> start = track( initial, on );

        if( start )
        {
            // (The arcs' bow is within the walk's own margin, BRAID_FAN_PARAMS::m_walkTolerance)
            std::vector<COPPER> others = m_copper;

            for( const COPPER& c : m_reserved )
            {
                if( c.m_net != aNet.m_net )
                    others.push_back( c );
            }

            for( const LAID& placed : m_placed )
            {
                for( const PIECE& piece : placed.m_pieces )
                {
                    if( piece.m_kind == BRAID_BUNDLE::PIECE_KIND::VIA )
                    {
                        others.push_back( { placed.m_net, -1, SEG( piece.m_pos, piece.m_pos ) } );
                        continue;
                    }

                    for( int k = 0; k < piece.m_line.SegmentCount(); k++ )
                        others.push_back( { placed.m_net, piece.m_layer, piece.m_line.CSegment( k ) } );
                }
            }

            SHAPE_LINE_CHAIN walked = m_params.m_fanWalk( start->m_line, on, aNet.m_net, others );

            if( walked.PointCount() >= 2 )
            {
                std::vector<VECTOR2D> pts;

                if( walked.CPoint( 0 ) != aNet.m_lane )
                    pts.push_back( lane );

                for( int k = 0; k < walked.PointCount(); k++ )
                    pts.emplace_back( walked.CPoint( k ) );

                if( walked.CLastPoint() != pad.m_pos )
                    pts.push_back( p );

                // Curved: its corners rounded when they have the room
                if( curved() )
                {
                    std::optional<std::vector<VECTOR2D>> round = rounded( pts, tmin );
                    std::optional<PIECE> piece = round ? track( *round, on ) : std::nullopt;

                    if( piece && clear( { *piece }, aNet.m_net ) )
                        return accept( { *piece }, FAN_HOW::WALKED );
                }

                std::optional<PIECE> piece = track( pts, on );

                if( piece && clear( { *piece }, aNet.m_net ) )
                    return accept( { *piece }, FAN_HOW::WALKED );
            }
        }
    }

    // Curved, nothing round reached the pad: the staircase's shapes, corners and all, rather
    // than leave the net out (BRAID_FAN_PARAMS::m_sharpFallback)
    if( curved() && m_fan.m_sharpFallback && !m_escaping )
    {
        const BRAID_FAN_PARAMS shape = m_fan;
        const double           escape = m_escape;
        double                 stagger = aStagger;

        m_fan.m_style = BRAID_FAN_PARAMS::STYLE::STAIRCASE;
        m_escape = m_width / 2.0 + m_clearance;

        RESULT sharp = place( aNet, stagger );

        m_fan = shape;
        m_escape = escape;

        if( sharp.m_how != FAN_HOW::NONE )
        {
            m_sharp++;

            if( sharp.m_how == FAN_HOW::STRAIGHT )
                sharp.m_how = FAN_HOW::SHAPED;

            return sharp;
        }
    }

    return result;
}


std::vector<BRAID_FAN::RESULT> BRAID_FAN::Build( const std::vector<NET_END>& aNets )
{
    planDelta( aNets );
    PlanVias( aNets );

    std::vector<RESULT> results = attempt( aNets, {} );

    auto score =
            []( const std::vector<RESULT>& aResults )
            {
                int none = 0;
                int other = 0;

                for( const RESULT& r : aResults )
                {
                    none += r.m_how == FAN_HOW::NONE;
                    other += r.m_how != FAN_HOW::STRAIGHT;
                }

                return std::make_pair( none, other );
            };

    // A net left out may only have been crowded out by a neighbour that took another shape
    // first: once more with the nets left out going first, the better of the two kept
    std::set<int> first;

    for( const RESULT& r : results )
    {
        if( r.m_how == FAN_HOW::NONE )
            first.insert( r.m_net );
    }

    if( !first.empty() && first.size() < aNets.size() )
    {
        std::vector<RESULT> again = attempt( aNets, first );

        if( score( again ) < score( results ) )
            results = std::move( again );
    }

    // A via fan that leaves nets out may have taken the room their own hops would have had:
    // once more with each via found on its own around its pad, then with the hops out of the
    // lanes' ends tried first, then with the vias along the pads' ways out only (the fans as
    // they were before the via fan); the best kept
    if( score( results ).first > 0 && !m_viaSpots.empty() )
    {
        const std::map<int, std::vector<VECTOR2D>> planned = m_viaSpots;
        const std::set<int>                        reserved = m_viaReserved;
        const std::map<int, std::vector<VECTOR2D>> delta = m_viaDelta;
        int                                        taken = 0;

        for( int k = 1; k <= 3 && score( results ).first > 0; k++ )
        {
            m_hopsFirst = k == 2;
            m_exitLineOnly = k == 3;
            m_viaReserved.clear();
            m_viaSpots.clear();
            m_viaDelta.clear();

            for( const auto& [net, list] : planned )
            {
                for( const NET_END& end : aNets )
                {
                    if( end.m_net == net )
                        m_viaSpots[net] = EscapeSpots( end.m_pad );
                }
            }

            std::vector<RESULT> again = attempt( aNets, {} );

            if( score( again ) < score( results ) )
            {
                results = std::move( again );
                taken = k;
            }
        }

        // As the kept one was made, for the tries after
        m_hopsFirst = taken == 2;
        m_exitLineOnly = taken == 3;

        if( !taken )
        {
            m_viaSpots = planned;
            m_viaReserved = reserved;
            m_viaDelta = delta;
        }
        else
        {
            for( auto& [net, list] : m_viaSpots )
            {
                for( const NET_END& end : aNets )
                {
                    if( end.m_net == net )
                        list = EscapeSpots( end.m_pad );
                }
            }
        }
    }

    // Pads on the layer their nets arrive on alone, left out with no way in on it (deep in a
    // field, behind others): each escapes through the other layer, diving out of its lane and
    // coming up by a via near its pad, those vias planned together as via fans (staggered rows
    // near the pads, and out of the lanes).  Only those nets are placed again, around what the
    // others have: a pass costs a few nets, not a fan
    if( score( results ).first > 0 && m_fan.m_viaFan && !m_exitLineOnly && aNets.size() > 1 )
    {
        std::set<int> escape;
        std::set<int> hopped;
        bool          leftOut = false;

        for( size_t i = 0; i < results.size(); i++ )
        {
            const NET_END& net = aNets[i];
            const bool     onIt = net.m_layer == m_params.m_frontLayer ? net.m_pad.m_onFront
                                                                       : net.m_pad.m_onBack;
            const bool     onOther = net.m_layer == m_params.m_frontLayer ? net.m_pad.m_onBack
                                                                          : net.m_pad.m_onFront;
            const bool     near = ( VECTOR2D( net.m_pad.m_pos ) - VECTOR2D( net.m_lane ) )
                                          .EuclideanNorm()
                              <= m_reach;

            if( results[i].m_how == FAN_HOW::NONE && onIt && !onOther && near )
            {
                escape.insert( net.m_net );
                leftOut = true;
            }
            else if( results[i].m_how == FAN_HOW::HOP && onIt && !onOther && near )
            {
                hopped.insert( net.m_net );
            }
        }

        // Two or more left out: those through a via already too, all their vias staggered
        // together; one alone takes what room the others leave it
        if( escape.size() > 1 )
            escape.insert( hopped.begin(), hopped.end() );

        if( leftOut )
        {
            // What the others have, as they have it
            const std::vector<RESULT> before = results;

            m_placed.clear();
            m_reserved.clear();

            for( const RESULT& r : results )
            {
                if( r.m_how != FAN_HOW::NONE && !escape.count( r.m_net ) )
                    m_placed.push_back( { r.m_net, r.m_pieces } );
            }

            std::map<int, std::vector<VECTOR2D>> spots = std::move( m_viaSpots );
            std::set<int>                        reserved = std::move( m_viaReserved );
            std::map<int, std::vector<VECTOR2D>> delta = std::move( m_viaDelta );
            const int                            rows = m_viaFanRows;

            // A net or two need no pattern: the spots around their pads, straight dives
            m_escapeNets = &escape;

            if( escape.size() > 2 )
            {
                m_upSpots = PlanVias( aNets );
                m_diving = true;
                m_diveSpots = PlanVias( aNets );
                m_diveDelta = m_viaDelta;
                m_diving = false;
            }
            else
            {
                for( const NET_END& net : aNets )
                {
                    if( escape.count( net.m_net ) )
                        m_upSpots[net.m_net] = EscapeSpots( net.m_pad );
                }
            }

            m_escapeNets = nullptr;
            m_viaSpots = std::move( spots );
            m_viaReserved = std::move( reserved );
            m_viaDelta = std::move( delta );
            m_viaFanRows = std::max( rows, m_viaFanRows );

            // The escaping nets' stubs kept free until each is placed, in lane order
            std::vector<size_t> order;

            for( size_t i = 0; i < aNets.size(); i++ )
            {
                if( escape.count( aNets[i].m_net ) )
                {
                    order.push_back( i );

                    for( const COPPER& c : stubsOf( aNets[i] ) )
                        m_reserved.push_back( c );
                }
            }

            for( size_t i : order )
            {
                const int net = aNets[i].m_net;

                m_reserved.erase( std::remove_if( m_reserved.begin(), m_reserved.end(),
                                                  [&]( const COPPER& aC )
                                                  {
                                                      return aC.m_net == net;
                                                  } ),
                                  m_reserved.end() );

                double stagger = 0.0;

                m_escaping = true;
                RESULT result = place( aNets[i], stagger );
                m_escaping = false;

                // Failing, its pieces of before when they are still clean
                if( result.m_how == FAN_HOW::NONE && before[i].m_how != FAN_HOW::NONE
                    && clear( before[i].m_pieces, net ) )
                {
                    result = before[i];
                }

                if( result.m_how != FAN_HOW::NONE )
                    m_placed.push_back( { net, result.m_pieces } );

                results[i] = std::move( result );
            }

            if( !( score( results ) < score( before ) ) )
                results = before;
        }
    }

    // Curved: a delta that leaves nets out may have crowded them, its pieces hugging theirs;
    // once more with every net on its own curve, staggered, the better kept
    if( score( results ).first > 0 && !m_deltaPaths.empty() )
    {
        m_deltaPaths.clear();

        std::vector<RESULT> again = attempt( aNets, {} );

        if( score( again ) < score( results ) )
            results = std::move( again );
    }

    keepPairsTogether( aNets, results );
    return results;
}


void BRAID_FAN::keepPairsTogether( const std::vector<NET_END>& aNets, std::vector<RESULT>& aResults )
{
    // A differential pair is never split by a hop: when one of a pair goes through the other
    // layer and the other reached its pad on its own, the other goes through it too if it can
    // (else the pair stays as it is, and the status says so)
    std::map<int, size_t> index;

    for( size_t i = 0; i < aNets.size(); i++ )
        index[aNets[i].m_net] = i;

    for( const auto& [p, n] : m_params.m_pairs )
    {
        if( !index.count( p ) || !index.count( n ) )
            continue;

        const size_t ip = index[p];
        const size_t in = index[n];
        const bool   hopP = aResults[ip].m_how == FAN_HOW::HOP;
        const bool   hopN = aResults[in].m_how == FAN_HOW::HOP;

        if( hopP == hopN || aResults[ip].m_how == FAN_HOW::NONE
            || aResults[in].m_how == FAN_HOW::NONE )
        {
            continue;
        }

        const size_t k = hopP ? in : ip;

        // Everything else as it is
        m_placed.clear();
        m_reserved.clear();

        for( const RESULT& r : aResults )
        {
            if( r.m_how != FAN_HOW::NONE && r.m_net != aNets[k].m_net )
                m_placed.push_back( { r.m_net, r.m_pieces } );
        }

        double stagger = 0.0;

        m_escaping = true;
        RESULT hop = place( aNets[k], stagger );
        m_escaping = false;

        if( hop.m_how == FAN_HOW::HOP )
            aResults[k] = std::move( hop );
    }

    // (trial 2, finding 5) Nor is a pair left half connected: when one of a pair reached its pad
    // and the other did not, the one left out is placed first, then its partner beside it; when
    // that fails too, the one left out goes through the other layer if it can, and else the
    // pair is left out together (the status says the pair is out)
    for( const auto& [p, n] : m_params.m_pairs )
    {
        if( !index.count( p ) || !index.count( n ) )
            continue;

        const size_t ip = index[p];
        const size_t in = index[n];
        const bool   outP = aResults[ip].m_how == FAN_HOW::NONE;
        const bool   outN = aResults[in].m_how == FAN_HOW::NONE;

        if( outP == outN )
            continue;

        const size_t missing = outP ? ip : in;
        const size_t partner = outP ? in : ip;

        auto placeWith =
                [&]( const std::set<size_t>& aWithout )
                {
                    m_placed.clear();
                    m_reserved.clear();

                    for( size_t i = 0; i < aResults.size(); i++ )
                    {
                        if( !aWithout.count( i ) && aResults[i].m_how != FAN_HOW::NONE )
                            m_placed.push_back( { aResults[i].m_net, aResults[i].m_pieces } );
                    }
                };

        // The one left out first, its partner after it
        placeWith( { missing, partner } );

        double stagger = 0.0;
        RESULT first = place( aNets[missing], stagger );

        if( first.m_how != FAN_HOW::NONE )
        {
            m_placed.push_back( { first.m_net, first.m_pieces } );

            stagger = 0.0;
            RESULT second = place( aNets[partner], stagger );

            if( second.m_how != FAN_HOW::NONE )
            {
                aResults[missing] = std::move( first );
                aResults[partner] = std::move( second );
                continue;
            }
        }

        // Through the other layer, beside its partner as it is
        placeWith( { missing } );
        stagger = 0.0;
        m_escaping = true;
        RESULT hop = place( aNets[missing], stagger );
        m_escaping = false;

        if( hop.m_how != FAN_HOW::NONE )
        {
            aResults[missing] = std::move( hop );
            continue;
        }

        // Out together
        aResults[partner].m_how = FAN_HOW::NONE;
        aResults[partner].m_pieces.clear();
    }
}


std::vector<BRAID_FAN::COPPER> BRAID_FAN::stubsOf( const NET_END& aNet ) const
{
    std::vector<COPPER> out;
    const VECTOR2D      p( aNet.m_pad.m_pos );
    const VECTOR2D      exit = ExitOf( aNet.m_pad, m_origin - p, m_a );
    const VECTOR2I      x = grid( p + exit * ( PadExtent( aNet.m_pad, exit ) + m_escape ) );
    const double        stub = m_width + m_clearance;

    out.push_back( { aNet.m_net, aNet.m_layer,
                     SEG( aNet.m_lane, grid( VECTOR2D( aNet.m_lane ) + m_a * stub ) ) } );

    if( aNet.m_pad.m_onFront )
        out.push_back( { aNet.m_net, m_params.m_frontLayer, SEG( aNet.m_pad.m_pos, x ) } );

    if( aNet.m_pad.m_onBack )
        out.push_back( { aNet.m_net, m_params.m_backLayer, SEG( aNet.m_pad.m_pos, x ) } );

    if( aNet.m_pad.m_ownLayer >= 0 )
        out.push_back( { aNet.m_net, aNet.m_pad.m_ownLayer, SEG( aNet.m_pad.m_pos, x ) } );

    return out;
}


std::vector<BRAID_FAN::RESULT> BRAID_FAN::attempt( const std::vector<NET_END>& aNets,
                                                   const std::set<int>& aFirst )
{
    std::vector<RESULT> results( aNets.size() );

    // Where each net must go across the fan, and the stubs kept free for it until it is placed:
    // out of its lane's end, and out of its pad
    struct ORDER
    {
        size_t m_index;
        double m_lane;
        double m_side;
    };

    std::vector<ORDER> straight, up, down;
    const double       stub = m_width + m_clearance;

    m_reserved.clear();
    m_placed.clear();
    m_walks = 0;
    m_sharp = 0;

    for( size_t i = 0; i < aNets.size(); i++ )
    {
        const NET_END& net = aNets[i];
        const VECTOR2D p( net.m_pad.m_pos );
        const VECTOR2D exit = ExitOf( net.m_pad, m_origin - p, m_a );
        // Where its track on this layer goes: its pad's exit point, or the via fan's via
        auto           viaDelta = m_viaDelta.find( net.m_net );
        const VECTOR2D x = viaDelta != m_viaDelta.end()
                                   ? viaDelta->second.back()
                                   : p + exit * ( PadExtent( net.m_pad, exit ) + m_escape );
        const double   lane = ( VECTOR2D( net.m_lane ) - m_origin ).Dot( m_n );
        const double   across = ( x - VECTOR2D( net.m_lane ) ).Dot( m_n );

        if( std::abs( across ) < m_width / 10.0 )
            straight.push_back( { i, lane, 0.0 } );
        else if( across > 0.0 )
            up.push_back( { i, lane, 1.0 } );
        else
            down.push_back( { i, lane, -1.0 } );

        // A net of the via fan's delta keeps no stub out of its lane: the delta keeps its curves
        // apart, each leaving its lane at once
        for( const COPPER& c : stubsOf( net ) )
        {
            if( !( m_viaDelta.count( net.m_net ) && c.m_seg.A == net.m_lane ) )
                m_reserved.push_back( c );
        }

        // The via fan's via for it (PlanVias()), kept free until it is placed, when it fits
        if( m_viaReserved.count( net.m_net ) )
        {
            const VECTOR2I v = grid( m_viaSpots[net.m_net].front() );
            m_reserved.push_back( { net.m_net, -1, SEG( v, v ) } );
        }
    }

    // Each way, the net furthest along it turns first
    std::sort( up.begin(), up.end(),
               []( const ORDER& aA, const ORDER& aB ) { return aA.m_lane > aB.m_lane; } );
    std::sort( down.begin(), down.end(),
               []( const ORDER& aA, const ORDER& aB ) { return aA.m_lane < aB.m_lane; } );

    // The nets asked to go first, first, each in its own way's order
    std::vector<ORDER> early;

    for( std::vector<ORDER>* group : { &straight, &up, &down } )
    {
        for( auto it = group->begin(); it != group->end(); )
        {
            if( aFirst.count( aNets[it->m_index].m_net ) )
            {
                early.push_back( *it );
                it = group->erase( it );
            }
            else
            {
                ++it;
            }
        }
    }

    for( const std::vector<ORDER>* group : { &early, &straight, &up, &down } )
    {
        double stagger = 0.0;

        for( const ORDER& order : *group )
        {
            const NET_END& net = aNets[order.m_index];

            m_reserved.erase( std::remove_if( m_reserved.begin(), m_reserved.end(),
                                              [&]( const COPPER& aC )
                                              {
                                                  return aC.m_net == net.m_net;
                                              } ),
                              m_reserved.end() );

            RESULT result = place( net, stagger );

            if( result.m_how != FAN_HOW::NONE )
                m_placed.push_back( { net.m_net, result.m_pieces } );

            results[order.m_index] = std::move( result );
        }
    }

    return results;
}

} // namespace PNS
