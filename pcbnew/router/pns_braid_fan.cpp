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
#include <map>
#include <mutex>
#include <set>

#include <math/util.h>

namespace PNS {

namespace {

/// Most staggers tried per net and shape.
constexpr int MAX_STAGGERS = 24;

/// Staggers tried for each via spot of a hop.
constexpr int MAX_HOP_STAGGERS = 8;

/// Via spots tried out of the lane and near the pad, for a hop.
constexpr int MAX_VIA_SPOTS = 6;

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


std::vector<std::vector<VECTOR2D>> BRAID_FAN::DeltaCurves( const BRAID_FAN_PARAMS& aFan,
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

                    if( angleOf( way[k][aFrom + 1] - a, way[k][aTo] - way[k][aTo - 1] )
                        > aFan.m_arcStep )
                    {
                        return true;
                    }

                    for( int q = 1; q < 4; q++ )
                    {
                        const int m = aFrom + ( aTo - aFrom ) * q / 4;

                        if( m <= aFrom || m >= aTo )
                            continue;

                        if( std::abs( crossOf( d, way[k][m] - a ) ) / len > aFan.m_chordError )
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
        if( strays( anchor, j + 1 ) && !shortChord( anchor, j ) )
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
                if( angleOf( path[i] - path[i - 1], path[i + 1] - path[i] ) <= aFan.m_arcStep )
                    continue;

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
    const int    viaViaGap = 2 * m_viaRadius + m_clearance;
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

                const BOX2I copperBox = boxOf( aCopper.m_seg );

                if( !near( copperBox, pieceBox, reach ) )
                    return false;

                if( aPiece.m_kind == BRAID_BUNDLE::PIECE_KIND::VIA )
                {
                    const int d = aCopper.m_seg.Distance( aPiece.m_pos );
                    return d < ( copperVia ? viaViaGap : viaTrackGap );
                }

                if( !copperVia && aCopper.m_layer != aPiece.m_layer )
                    return false;

                const SHAPE_LINE_CHAIN& line = aPiece.m_line;

                for( int k = 0; k < line.SegmentCount(); k++ )
                {
                    const SEG seg = line.CSegment( k );

                    if( !near( boxOf( seg ), copperBox, reach ) )
                        continue;

                    if( copperVia ? seg.Distance( aCopper.m_seg.A ) < viaTrackGap
                                  : seg.Distance( aCopper.m_seg ) < trackGap )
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
                    return ( aPad.m_onFront || aPad.m_onBack )
                           && PadDistance( aPad, SEG( aPiece.m_pos, aPiece.m_pos ) ) < padViaGap;
                }

                const bool on = ( aPiece.m_layer == front && aPad.m_onFront )
                                || ( aPiece.m_layer == back && aPad.m_onBack );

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

    // Curved: the delta's curve first, when it has one for this net
    if( padOn( on ) )
    {
        auto it = m_deltaPaths.find( aNet.m_net );

        if( it != m_deltaPaths.end() )
        {
            std::optional<PIECE> piece = track( it->second, on );

            if( piece && clear( { *piece }, aNet.m_net ) )
                return accept( { *piece }, FAN_HOW::STRAIGHT );
        }
    }

    if( padOn( on ) )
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

    // A pad on the other layer only: along this layer to a via near the pad, then in
    if( padOn( other ) && !padOn( on ) )
    {
        for( int k = 0; k < MAX_VIA_SPOTS; k++ )
        {
            const double   tv = PadExtent( pad, exit ) + m_viaRadius + m_clearance + k * m_step * 2;
            const VECTOR2D v = p + exit * tv;

            bool done = visitPaths( lane, v, exit, 0.0, aStagger, true, false,
                                    [&]( FAN_PATH& c )
                                    {
                                        std::optional<PIECE> near = track( c.m_pts, on );
                                        std::optional<PIECE> in = track( { v, p }, other );

                                        if( !near || !in )
                                            return false;

                                        std::vector<PIECE> pieces = { *near, via( v ), *in };

                                        if( !clear( pieces, aNet.m_net ) )
                                            return false;

                                        if( c.m_primary )
                                            aStagger = std::max( aStagger, c.m_stagger );

                                        accept( std::move( pieces ), FAN_HOW::HOP );
                                        return true;
                                    } );

            if( done )
                return result;
        }
    }

    // Out of the lane by a via, along the other layer: onto the pad when it is there, else up
    // by a via near the pad
    for( int j = 0; j < MAX_VIA_SPOTS; j++ )
    {
        const VECTOR2D q = lane + m_a * ( std::max( 0.0, aStagger ) + j * viaStep / 2.0 );
        std::optional<PIECE> out = track( { lane, q }, on );

        if( padOn( other ) )
        {
            bool done = visitPaths( q, p, exit, tmin, 0.0, true, true,
                                    [&]( FAN_PATH& c )
                                    {
                                        std::optional<PIECE> run = track( c.m_pts, other );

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
        else if( padOn( on ) )
        {
            for( int k = 0; k < MAX_VIA_SPOTS / 2; k++ )
            {
                const double   tv = PadExtent( pad, exit ) + m_viaRadius + m_clearance
                                    + k * m_step * 2;
                const VECTOR2D v = p + exit * tv;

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

    // Walked around what is in the way, on the layer it arrives on
    if( padOn( on ) && m_params.m_fanWalk && m_fan.m_walk && m_walks < MAX_WALKS )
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
    if( curved() && m_fan.m_sharpFallback )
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

    // Curved: a delta that leaves nets out may have crowded them, its pieces hugging theirs;
    // once more with every net on its own curve, staggered, the better kept
    if( score( results ).first > 0 && !m_deltaPaths.empty() )
    {
        m_deltaPaths.clear();

        std::vector<RESULT> again = attempt( aNets, {} );

        if( score( again ) < score( results ) )
            results = std::move( again );
    }

    return results;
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
        const VECTOR2D x = p + exit * ( PadExtent( net.m_pad, exit ) + m_escape );
        const double   lane = ( VECTOR2D( net.m_lane ) - m_origin ).Dot( m_n );
        const double   across = ( x - VECTOR2D( net.m_lane ) ).Dot( m_n );

        if( std::abs( across ) < m_width / 10.0 )
            straight.push_back( { i, lane, 0.0 } );
        else if( across > 0.0 )
            up.push_back( { i, lane, 1.0 } );
        else
            down.push_back( { i, lane, -1.0 } );

        m_reserved.push_back( { net.m_net, net.m_layer,
                                SEG( net.m_lane, grid( VECTOR2D( net.m_lane ) + m_a * stub ) ) } );

        if( net.m_pad.m_onFront )
            m_reserved.push_back( { net.m_net, m_params.m_frontLayer, SEG( net.m_pad.m_pos, grid( x ) ) } );

        if( net.m_pad.m_onBack )
            m_reserved.push_back( { net.m_net, m_params.m_backLayer, SEG( net.m_pad.m_pos, grid( x ) ) } );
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
