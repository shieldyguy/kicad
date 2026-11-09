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

#include "pns_braid_bundle.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <set>
#include <tuple>

#include <geometry/seg.h>
#include <math/util.h>

namespace PNS {

namespace {

/// Slack added to the pitch so rounding every vertex to the IU grid never eats the clearance.
constexpr int PITCH_HEADROOM = 10;

/// Points closer than this to the straight line through their neighbours are dropped.
constexpr int SIMPLIFY_TOLERANCE = 2;

/// Rounded corners are approximated by chords turning at most this much each.
constexpr double ARC_STEP = M_PI / 18.0;

/// Arclengths closer than this are the same place on the spine.
constexpr double S_EPSILON = 1e-6;

/// Obstacle probes look this many pitches ahead at a time before bisecting a blocked cell.
constexpr double PROBE_CELL_PITCHES = 2.0;

/// A net's back-layer stretches closer than this many pitches merge into one.
constexpr double MERGE_PITCHES = 4.0;

/// A detour shifts the bundle sideways by at most this many bundle widths.
constexpr double MAX_DEFLECT_WIDTHS = 3.0;

/// Spans blocked on both layers closer than this many bundle widths may share one detour.
constexpr double JOIN_DETOUR_WIDTHS = 3.0;

/// Trial builds of a deflected spine, at most, per bundle: each one probes the whole spine.
constexpr int MAX_DETOUR_TRIALS = 8;

/// The steepest a detour leaves and rejoins its straight.
constexpr double MAX_RAMP_ANGLE = M_PI / 6.0;

/// Below this a detour's ramp is too shallow to be worth it.
constexpr double MIN_RAMP_ANGLE = M_PI / 90.0;


VECTOR2D unit( const VECTOR2D& aV )
{
    double n = aV.EuclideanNorm();
    return n > 0.0 ? aV / n : VECTOR2D( 0, 0 );
}


VECTOR2D leftNormal( const VECTOR2D& aT )
{
    return VECTOR2D( -aT.y, aT.x );
}


double cross( const VECTOR2D& aA, const VECTOR2D& aB )
{
    return aA.x * aB.y - aA.y * aB.x;
}


VECTOR2D rotate( const VECTOR2D& aV, double aAngle )
{
    double c = std::cos( aAngle );
    double s = std::sin( aAngle );
    return VECTOR2D( aV.x * c - aV.y * s, aV.x * s + aV.y * c );
}


double smoothstep( double aU )
{
    if( aU <= 0.0 )
        return 0.0;

    if( aU >= 1.0 )
        return 1.0;

    return aU * aU * ( 3.0 - 2.0 * aU );
}


VECTOR2I toGrid( const VECTOR2D& aP )
{
    return VECTOR2I( KiROUND( aP.x ), KiROUND( aP.y ) );
}


/**
 * Drop repeated points and points that lie within SIMPLIFY_TOLERANCE of the straight segment
 * that replaces them; the ends stay.
 */
std::vector<VECTOR2I> simplify( const std::vector<VECTOR2I>& aPts )
{
    std::vector<VECTOR2I> pts;

    for( const VECTOR2I& p : aPts )
    {
        if( pts.empty() || pts.back() != p )
            pts.push_back( p );
    }

    if( pts.size() < 3 )
        return pts;

    std::vector<VECTOR2I> out = { pts.front() };
    size_t                anchor = 0;

    for( size_t i = 1; i + 1 < pts.size(); i++ )
    {
        SEG  chord( pts[anchor], pts[i + 1] );
        bool straight = true;

        for( size_t k = anchor + 1; k <= i && straight; k++ )
            straight = chord.Distance( pts[k] ) <= SIMPLIFY_TOLERANCE;

        if( !straight )
        {
            out.push_back( pts[i] );
            anchor = i;
        }
    }

    out.push_back( pts.back() );
    return out;
}


SHAPE_LINE_CHAIN chainOf( const std::vector<VECTOR2I>& aPts )
{
    SHAPE_LINE_CHAIN chain;

    for( const VECTOR2I& p : aPts )
        chain.Append( p );

    return chain;
}

} // namespace


BRAID_BUNDLE::BRAID_BUNDLE( const std::vector<PAD_END>& aStart, const std::vector<PAD_END>& aEnd,
                            const std::vector<VECTOR2I>& aSpine, const PARAMS& aParams ) :
        m_params( aParams ),
        m_valid( false ),
        m_fits( false ),
        m_lanes( 0 ),
        m_pitch( 0 ),
        m_radius( 0.0 ),
        m_length( 0.0 ),
        m_runway( 0.0 ),
        m_lead( 0.0 ),
        m_step( 1.0 ),
        m_probes( 0 )
{
    build( aStart, aEnd, aSpine );
}


BRAID_BUNDLE::~BRAID_BUNDLE() = default;


const BRAID_BUNDLE::RUN* BRAID_BUNDLE::RunOf( int aNet ) const
{
    for( const RUN& run : m_runs )
    {
        if( run.m_net == aNet )
            return &run;
    }

    return nullptr;
}


const char* BRAID_BUNDLE::ProblemName( PROBLEM_KIND aKind )
{
    switch( aKind )
    {
    case PROBLEM_KIND::CORNER:       return "corner sharpened";
    case PROBLEM_KIND::SQUEEZED:     return "stages squeezed";
    case PROBLEM_KIND::BLOCKED_BOTH: return "blocked on both layers";
    case PROBLEM_KIND::NO_VIA_SPOT:  return "no via spot for an underpass";
    }

    return "";
}


const std::vector<BRAID_BUNDLE::SPAN>& BRAID_BUNDLE::Blocked( int aLayer ) const
{
    return aLayer == m_params.m_backLayer ? m_blockedBack : m_blockedFront;
}


VECTOR2I BRAID_BUNDLE::PointAt( double aS, double aOffset ) const
{
    if( m_path.size() < 2 )
        return VECTOR2I();

    return toGrid( pointAt( aS, aOffset ) );
}


SHAPE_LINE_CHAIN BRAID_BUNDLE::LaneLine( int aNet, double aS0, double aS1 ) const
{
    SHAPE_LINE_CHAIN chain;

    if( m_path.size() < 2 || !m_plan )
        return chain;

    auto lanePoint =
            [&]( double aS )
            {
                return toGrid( pointAt( aS, offsetOf( laneAt( aNet, aS ) ) ) );
            };

    chain.Append( lanePoint( aS0 ) );

    for( double s : m_cum )
    {
        if( s > aS0 + S_EPSILON && s < aS1 - S_EPSILON )
            chain.Append( lanePoint( s ) );
    }

    chain.Append( lanePoint( aS1 ) );
    return chain;
}


double BRAID_BUNDLE::StageNudge( int aStage ) const
{
    for( size_t k = 0; k < m_windows.size() && k < m_baseWindows.size(); k++ )
    {
        if( m_windows[k].m_stage == aStage )
            return m_windows[k].m_s0 - m_baseWindows[k].m_s0;
    }

    return 0.0;
}


double BRAID_BUNDLE::ArclengthAt( const VECTOR2I& aP, double* aDistance ) const
{
    const VECTOR2D p( aP );
    double         best = std::numeric_limits<double>::max();
    double         at = 0.0;

    for( size_t j = 0; j < m_tangent.size(); j++ )
    {
        const double len = m_cum[j + 1] - m_cum[j];
        const double u = std::clamp( ( p - m_path[j] ).Dot( m_tangent[j] ), 0.0, len );
        const double d = ( m_path[j] + m_tangent[j] * u - p ).EuclideanNorm();

        if( d < best )
        {
            best = d;
            at = m_cum[j] + u;
        }
    }

    if( aDistance )
        *aDistance = best;

    return at;
}


void BRAID_BUNDLE::lineBounds( const VECTOR2D& aA, const VECTOR2D& aT, double aLength,
                               double aCoarse, std::vector<double>& aOut ) const
{
    // Distances from aA where the line coordinate (from the foot of the origin on the line) is
    // a whole number of coarse steps.  They depend on the line, not on where the stretch of it
    // starts, so a stretch that only got longer or shorter cuts the same cells as before.  A
    // cut within a step of either end is left out: no sliver cells.
    const double u0 = aA.Dot( aT );

    for( double k = std::ceil( ( u0 + m_step ) / aCoarse ); ; k++ )
    {
        const double d = k * aCoarse - u0;

        if( d >= aLength - m_step )
            break;

        aOut.push_back( d );
    }
}


void BRAID_BUNDLE::addProblem( PROBLEM_KIND aKind, double aS0, double aS1 )
{
    m_problems.push_back( { aKind, aS0, aS1 } );
    m_fits = false;
}


bool BRAID_BUNDLE::overlaps( const std::vector<SPAN>& aSpans, double aA, double aB ) const
{
    for( const SPAN& span : aSpans )
    {
        if( span.m_s0 <= aB && span.m_s1 >= aA )
            return true;
    }

    return false;
}


int BRAID_BUNDLE::ViaCount() const
{
    int count = 0;

    for( const RUN& run : m_runs )
    {
        for( const PIECE& piece : run.m_pieces )
        {
            if( piece.m_kind == PIECE_KIND::VIA )
                count++;
        }
    }

    return count;
}


void BRAID_BUNDLE::build( const std::vector<PAD_END>& aStart, const std::vector<PAD_END>& aEnd,
                          const std::vector<VECTOR2I>& aSpine )
{
    // The spine without repeated points or straight-through vertices
    std::vector<VECTOR2D> spine;

    for( const VECTOR2I& p : aSpine )
    {
        VECTOR2D q( p );

        if( spine.empty() || ( q - spine.back() ).EuclideanNorm() >= 1.0 )
            spine.push_back( q );
    }

    for( size_t i = 1; i + 1 < spine.size(); )
    {
        VECTOR2D tin = unit( spine[i] - spine[i - 1] );
        VECTOR2D tout = unit( spine[i + 1] - spine[i] );

        if( std::abs( cross( tin, tout ) ) < 1e-9 && tin.Dot( tout ) > 0.0 )
            spine.erase( spine.begin() + i );
        else
            i++;
    }

    if( spine.size() < 2 || aStart.empty() )
        return;

    // Lane orders: across the first spine direction at the start, the last one at the end
    auto orderAcross =
            []( const std::vector<PAD_END>& aPads, const VECTOR2D& aOrigin, const VECTOR2D& aT )
            {
                VECTOR2D n = leftNormal( aT );
                std::vector<std::tuple<double, double, int>> keyed;

                for( const PAD_END& pad : aPads )
                {
                    VECTOR2D d = VECTOR2D( pad.m_pos ) - aOrigin;
                    keyed.emplace_back( d.Dot( n ), d.Dot( aT ), pad.m_net );
                }

                std::sort( keyed.begin(), keyed.end() );

                std::vector<int> order;

                for( const std::tuple<double, double, int>& key : keyed )
                    order.push_back( std::get<2>( key ) );

                return order;
            };

    std::vector<int> startOrder = orderAcross( aStart, spine.front(),
                                               unit( spine[1] - spine[0] ) );
    std::vector<int> targetOrder = orderAcross( aEnd, spine.back(),
                                                unit( spine.back() - spine[spine.size() - 2] ) );

    // Due is uniform for now: stages go in group order
    m_plan = std::make_unique<BRAID_PLAN>( startOrder, targetOrder, std::map<int, double>(),
                                           m_params.m_groups );

    if( !m_plan->IsValid() )
    {
        m_plan.reset();
        return;
    }

    const int width = m_params.m_trackWidth;
    const int clearance = m_params.m_clearance;

    m_lanes = (int) startOrder.size();

    // Keeps the motion in a stage window clear of the window's vias
    m_lead = m_params.m_viaDiameter / 2.0 + width / 2.0 + clearance + PITCH_HEADROOM;
    m_step = std::max( 1.0, width / 2.0 );

    // The geometry that follows from a spine and a pitch: the rounded spine, its runways, and
    // what the obstacles do along it
    auto geometry =
            [&]( const std::vector<VECTOR2D>& aSpine, int aPitch )
            {
                m_pitch = aPitch;
                m_problems.clear();
                m_fits = true;

                // The innermost lane keeps a pitch of radius, so no offset folds
                double halfSpan = ( m_lanes - 1 ) / 2.0 * m_pitch;
                m_radius = halfSpan + m_pitch;

                roundSpine( aSpine );

                m_length = m_cum.back();
                m_runway = std::max( 2.0 * m_pitch, halfSpan );

                for( const auto& [a, b] : m_corners )
                    addProblem( PROBLEM_KIND::CORNER, m_cum[a], m_cum[b] );

                probeObstacles();
                findUnderpasses();
            };

    // Every lane is wide enough for a via beside its neighbour's track or via whenever a via
    // may land in it: with any stage, or once the front layer is blocked somewhere (an
    // underpass puts a via in every lane).  Wasteful but safe; tightening the pitch and
    // staggering vias is later work.
    const int viaPitch = m_params.m_viaDiameter + clearance + PITCH_HEADROOM;
    const int trackPitch = width + clearance + PITCH_HEADROOM;

    auto shape =
            [&]( const std::vector<VECTOR2D>& aSpine )
            {
                geometry( aSpine, m_plan->StageCount() > 0 ? viaPitch : trackPitch );

                if( m_pitch != viaPitch && !m_blockedFront.empty() )
                    geometry( aSpine, viaPitch );
            };

    shape( spine );
    pushOff( spine, shape );

    m_deflectedSpine.clear();

    for( const VECTOR2D& p : spine )
        m_deflectedSpine.push_back( toGrid( p ) );

    layoutWindows();
    buildRuns( aStart, aEnd );

    m_valid = true;
}


void BRAID_BUNDLE::roundSpine( const std::vector<VECTOR2D>& aSpine )
{
    m_path = { aSpine.front() };
    m_onArc.clear();
    m_corners.clear();

    auto append =
            [&]( const VECTOR2D& aP, bool aArc )
            {
                if( ( aP - m_path.back() ).EuclideanNorm() < 1.0 )
                    return;

                m_path.push_back( aP );
                m_onArc.push_back( aArc );
            };

    const size_t last = aSpine.size() - 1;

    for( size_t i = 1; i < last; i++ )
    {
        VECTOR2D tin = unit( aSpine[i] - aSpine[i - 1] );
        VECTOR2D tout = unit( aSpine[i + 1] - aSpine[i] );
        double   theta = std::acos( std::clamp( tin.Dot( tout ), -1.0, 1.0 ) );
        double   side = cross( tin, tout ) > 0.0 ? 1.0 : -1.0;

        // A corner may take all of an end segment but only half of one it shares
        double availIn = ( aSpine[i] - aSpine[i - 1] ).EuclideanNorm() * ( i == 1 ? 1.0 : 0.5 );
        double availOut = ( aSpine[i + 1] - aSpine[i] ).EuclideanNorm()
                          * ( i + 1 == last ? 1.0 : 0.5 );
        double avail = std::min( availIn, availOut );

        if( theta > M_PI - 1e-6 )
        {
            // A reversal cannot be rounded at all
            append( aSpine[i], false );
            m_corners.emplace_back( (int) m_path.size() - 1, (int) m_path.size() - 1 );
            continue;
        }

        double radius = m_radius;
        double tangent = radius * std::tan( theta / 2.0 );
        bool   sharpened = false;

        if( tangent > avail )
        {
            tangent = avail;
            radius = tangent / std::tan( theta / 2.0 );
            sharpened = true;
        }

        VECTOR2D a = aSpine[i] - tin * tangent;
        VECTOR2D b = aSpine[i] + tout * tangent;
        VECTOR2D centre = a + leftNormal( tin ) * ( side * radius );
        int      steps = std::max( 1, (int) std::ceil( theta / ARC_STEP ) );

        append( a, false );
        int first = (int) m_path.size() - 1;

        for( int k = 1; k < steps; k++ )
            append( centre + rotate( a - centre, side * theta * k / steps ), true );

        append( b, true );

        if( sharpened )
            m_corners.emplace_back( first, (int) m_path.size() - 1 );
    }

    append( aSpine.back(), false );

    m_tangent.clear();
    m_normal.clear();
    m_cum = { 0.0 };
    m_roundedSpine.clear();

    for( size_t j = 0; j + 1 < m_path.size(); j++ )
    {
        VECTOR2D d = m_path[j + 1] - m_path[j];
        m_tangent.push_back( unit( d ) );
        m_normal.push_back( leftNormal( m_tangent.back() ) );
        m_cum.push_back( m_cum.back() + d.EuclideanNorm() );
    }

    for( const VECTOR2D& p : m_path )
        m_roundedSpine.push_back( toGrid( p ) );
}


int BRAID_BUNDLE::countProblems( PROBLEM_KIND aKind ) const
{
    int count = 0;

    for( const PROBLEM& problem : m_problems )
    {
        if( problem.m_kind == aKind )
            count++;
    }

    return count;
}


void BRAID_BUNDLE::pushOff( std::vector<VECTOR2D>& aSpine,
                            const std::function<void( const std::vector<VECTOR2D>& )>& aShape )
{
    m_deflections.clear();

    if( !m_params.m_trackBlocked )
        return;

    // Middles of spans no detour gets past, so they are not tried again
    std::vector<VECTOR2D> givenUp;
    int                   trials = 0;

    while( trials < MAX_DETOUR_TRIALS )
    {
        std::vector<SPAN> both;

        for( const PROBLEM& problem : m_problems )
        {
            if( problem.m_kind == PROBLEM_KIND::BLOCKED_BOTH )
                both.push_back( { problem.m_s0, problem.m_s1 } );
        }

        std::sort( both.begin(), both.end(),
                   []( const SPAN& aA, const SPAN& aB )
                   {
                       return aA.m_s0 < aB.m_s0;
                   } );

        const double width = 2.0 * HalfWidth() + m_pitch;
        size_t       first = both.size();
        VECTOR2D     middle;

        for( size_t i = 0; i < both.size() && first == both.size(); i++ )
        {
            middle = pointAt( ( both[i].m_s0 + both[i].m_s1 ) / 2.0, 0.0 );
            first = i;

            for( const VECTOR2D& spot : givenUp )
            {
                if( ( spot - middle ).EuclideanNorm() < width )
                    first = both.size();
            }
        }

        if( first == both.size() )
            break;

        // The span alone first; then with the spans close after it, in one detour
        SPAN span = both[first];
        int  spans = 1;

        for( size_t i = first + 1; i < both.size(); i++ )
        {
            if( both[i].m_s0 - span.m_s1 >= JOIN_DETOUR_WIDTHS * width )
                break;

            span.m_s1 = std::max( span.m_s1, both[i].m_s1 );
            spans++;
        }

        if( deflect( aSpine, both[first], 1, trials, aShape ) )
            continue;

        if( spans > 1 && trials < MAX_DETOUR_TRIALS
            && deflect( aSpine, span, spans, trials, aShape ) )
        {
            continue;
        }

        givenUp.push_back( middle );
    }
}


namespace {

/// Arclength along aPts at each of its vertices.
std::vector<double> arclengths( const std::vector<VECTOR2D>& aPts )
{
    std::vector<double> cum = { 0.0 };

    for( size_t i = 0; i + 1 < aPts.size(); i++ )
        cum.push_back( cum.back() + ( aPts[i + 1] - aPts[i] ).EuclideanNorm() );

    return cum;
}


/// The arclength along aPts (aCum its arclengths) of its point nearest aP.
double arclengthOf( const std::vector<VECTOR2D>& aPts, const std::vector<double>& aCum,
                    const VECTOR2D& aP )
{
    double best = std::numeric_limits<double>::max();
    double at = 0.0;

    for( size_t i = 0; i + 1 < aPts.size(); i++ )
    {
        const double   len = aCum[i + 1] - aCum[i];
        const VECTOR2D t = unit( aPts[i + 1] - aPts[i] );
        const double   u = std::clamp( ( aP - aPts[i] ).Dot( t ), 0.0, len );
        const double   d = ( aPts[i] + t * u - aP ).EuclideanNorm();

        if( d < best )
        {
            best = d;
            at = aCum[i] + u;
        }
    }

    return at;
}


/// The segment arclength aC lies on, by the arclengths aCum of its polyline.
int segmentAt( const std::vector<double>& aCum, double aC )
{
    int i = (int) ( std::upper_bound( aCum.begin(), aCum.end(), aC ) - aCum.begin() ) - 1;

    return std::clamp( i, 0, (int) aCum.size() - 2 );
}


/// The turn at vertex aI of aPts, 0 to pi.
double turnAt( const std::vector<VECTOR2D>& aPts, size_t aI )
{
    const VECTOR2D tin = unit( aPts[aI] - aPts[aI - 1] );
    const VECTOR2D tout = unit( aPts[aI + 1] - aPts[aI] );

    return std::acos( std::clamp( tin.Dot( tout ), -1.0, 1.0 ) );
}


/// How many corners of aPts a rounding of aRadius sharpens, by the rule roundSpine follows.
int sharpCorners( const std::vector<VECTOR2D>& aPts, double aRadius )
{
    const size_t last = aPts.size() - 1;
    int          count = 0;

    for( size_t i = 1; i < last; i++ )
    {
        const double theta = turnAt( aPts, i );
        const double availIn = ( aPts[i] - aPts[i - 1] ).EuclideanNorm() * ( i == 1 ? 1.0 : 0.5 );
        const double availOut = ( aPts[i + 1] - aPts[i] ).EuclideanNorm()
                                * ( i + 1 == last ? 1.0 : 0.5 );

        if( theta > M_PI - 1e-6 || aRadius * std::tan( theta / 2.0 ) > std::min( availIn, availOut ) )
            count++;
    }

    return count;
}

} // namespace


bool BRAID_BUNDLE::deflect( std::vector<VECTOR2D>& aSpine, const SPAN& aSpan, int aSpans,
                            int& aTrials,
                            const std::function<void( const std::vector<VECTOR2D>& )>& aShape )
{
    const std::vector<double> cum = arclengths( aSpine );
    const double              total = cum.back();
    const double              width = 2.0 * HalfWidth() + m_pitch;
    const double              limit = MAX_DEFLECT_WIDTHS * width;
    const double              step = m_pitch / 2.0;
    const double              radius = m_radius;

    // Where the span lies on the spine being deflected.  On a rounded corner it is beside the
    // corner's vertex, which then moves with the detour.
    double c0 = arclengthOf( aSpine, cum, pointAt( aSpan.m_s0, 0.0 ) );
    double c1 = arclengthOf( aSpine, cum, pointAt( aSpan.m_s1, 0.0 ) );

    if( c0 > c1 )
        std::swap( c0, c1 );

    // The smallest shift on each side that leaves the bundle open on at least one layer over
    // the span and a pitch either side, following the rounded spine (around its corners too);
    // then each a pitch further, should the smallest not do once the detour is rounded
    std::vector<double> shifts;
    bool                found[2] = { false, false };

    for( double d = step; d <= limit + S_EPSILON && !( found[0] && found[1] ); d += step )
    {
        for( int side = 0; side < 2; side++ )
        {
            const double shift = side == 0 ? d : -d;

            if( !found[side] && !shiftBlockedBoth( aSpan.m_s0 - m_pitch, aSpan.m_s1 + m_pitch, shift ) )
            {
                found[side] = true;
                shifts.push_back( shift );
            }
        }
    }

    for( size_t i = 0, n = shifts.size(); i < n; i++ )
    {
        const double further = shifts[i] + ( shifts[i] > 0.0 ? m_pitch : -m_pitch );

        if( std::abs( further ) <= limit + S_EPSILON )
            shifts.push_back( further );
    }

    // The tangent length the rounding takes at vertex aV of aSpine
    auto cornerAt =
            [&]( size_t aV )
            {
                if( aV == 0 || aV + 1 >= aSpine.size() )
                    return 0.0;

                return radius * std::tan( std::min( turnAt( aSpine, aV ), M_PI - 1e-3 ) / 2.0 );
            };

    // The point at arclength aC along aSpine, and the left normal there
    auto pointOn =
            [&]( double aC, VECTOR2D* aNormal )
            {
                const int      i = segmentAt( cum, aC );
                const VECTOR2D t = unit( aSpine[i + 1] - aSpine[i] );

                if( aNormal )
                    *aNormal = leftNormal( t );

                return aSpine[i] + t * ( aC - cum[i] );
            };

    // Where a ramp at aAngle to the spine leaves it before aRun (aDir -1) or rejoins it after
    // (aDir +1); -1 past either end.  A ramp end too close to the next vertex out for both
    // corners to round in full goes to that vertex instead: the ramp leaves from the corner.
    auto rampEnd =
            [&]( double aRun, double aShift, double aAngle, double aDir )
            {
                double c = aRun + aDir * std::abs( aShift ) / std::tan( aAngle );

                if( c < 0.0 || c > total )
                    return -1.0;

                const int    seg = segmentAt( cum, c );
                const size_t v = aDir < 0.0 ? seg : seg + 1;
                const double own = radius * std::tan( aAngle / 2.0 );
                const bool   end = v == 0 || v + 1 == aSpine.size();
                const double need = end ? own : 2.0 * std::max( own, cornerAt( v ) );

                if( std::abs( c - cum[v] ) < need )
                    c = cum[v];

                return c;
            };

    // The detour: the spine to aA, a ramp to the spine shifted aShift sideways from aRun0 to
    // aRun1 (each corner on that stretch moved out or in by its miter), a ramp back to the
    // spine at aB, and the rest of the spine.  Vertices under a ramp go.  With aMerge, a ramp
    // that would end within a corner's reach of a moved corner runs to that corner instead,
    // so the moved corner is the detour's bend.  Empty when the shifted stretch would fold.
    auto detour =
            [&]( double aA, double aRun0, double aRun1, double aB, double aShift, bool aMerge )
            {
                std::vector<VECTOR2D> pts;

                auto push =
                        [&]( const VECTOR2D& aP )
                        {
                            if( pts.empty() || ( aP - pts.back() ).EuclideanNorm() >= 1.0 )
                                pts.push_back( aP );
                        };

                std::vector<VECTOR2D> base;
                std::vector<VECTOR2D> shifted;
                VECTOR2D              n;

                base.push_back( pointOn( aRun0, &n ) );
                shifted.push_back( base.back() + n * aShift );

                for( size_t i = 1; i + 1 < aSpine.size(); i++ )
                {
                    if( cum[i] <= aRun0 || cum[i] >= aRun1 )
                        continue;

                    const VECTOR2D n0 = leftNormal( unit( aSpine[i] - aSpine[i - 1] ) );
                    const VECTOR2D n1 = leftNormal( unit( aSpine[i + 1] - aSpine[i] ) );
                    const double   k = 1.0 + n0.Dot( n1 );

                    if( k < 0.1 )
                        return std::vector<VECTOR2D>();

                    base.push_back( aSpine[i] );
                    shifted.push_back( aSpine[i] + ( n0 + n1 ) / k * aShift );
                }

                base.push_back( pointOn( aRun1, &n ) );
                shifted.push_back( base.back() + n * aShift );

                for( size_t j = 0; j + 1 < base.size(); j++ )
                {
                    const VECTOR2D along = base[j + 1] - base[j];

                    if( along.EuclideanNorm() >= 1.0
                        && ( shifted[j + 1] - shifted[j] ).Dot( along ) <= 0.0 )
                    {
                        return std::vector<VECTOR2D>();
                    }
                }

                if( aMerge && shifted.size() > 2
                    && ( shifted[1] - shifted[0] ).EuclideanNorm() < 2.0 * radius )
                {
                    shifted.erase( shifted.begin() );
                }

                if( aMerge && shifted.size() > 2
                    && ( shifted[shifted.size() - 1] - shifted[shifted.size() - 2] ).EuclideanNorm()
                               < 2.0 * radius )
                {
                    shifted.pop_back();
                }

                for( size_t i = 0; i < aSpine.size() && cum[i] <= aA + 1.0; i++ )
                    push( aSpine[i] );

                push( pointOn( aA, nullptr ) );

                for( const VECTOR2D& p : shifted )
                    push( p );

                push( pointOn( aB, nullptr ) );

                for( size_t i = 0; i < aSpine.size(); i++ )
                {
                    if( cum[i] >= aB - 1.0 )
                        push( aSpine[i] );
                }

                return pts;
            };

    // What this geometry knows, before a trial replaces it
    const int both = countProblems( PROBLEM_KIND::BLOCKED_BOTH );
    const int corners = countProblems( PROBLEM_KIND::CORNER );
    const int sharp = sharpCorners( aSpine, radius );
    bool      tried = false;

    for( double shift : shifts )
    {
        if( aTrials >= MAX_DETOUR_TRIALS )
            break;

        // Ramps as shallow as allowed while their two rounded corners still fit on them; when
        // that does not fit before an end or a corner, steeper; then with a shorter lead
        double base = MAX_RAMP_ANGLE;

        while( base > MIN_RAMP_ANGLE
               && std::abs( shift ) / std::sin( base ) < 2.0 * radius * std::tan( base / 2.0 ) )
        {
            base *= 0.8;
        }

        if( base <= MIN_RAMP_ANGLE )
            continue;

        std::vector<double> angles = { base };

        for( double steeper : { 2.0 * M_PI / 9.0, 5.0 * M_PI / 18.0, M_PI / 3.0 } )
        {
            if( steeper > base
                && std::abs( shift ) / std::sin( steeper ) >= 2.0 * radius * std::tan( steeper / 2.0 ) )
            {
                angles.push_back( steeper );
            }
        }

        std::vector<VECTOR2D> trial;
        double                leave = 0.0;
        double                rejoin = 0.0;

        for( double lead : { (double) m_pitch, m_pitch / 2.0 } )
        {
            for( size_t i = 0; i < angles.size() && trial.empty(); i++ )
            {
                for( size_t o = 0; o < angles.size() && trial.empty(); o++ )
                {
                    // The rounded corner at each end of the shifted stretch takes this much of
                    // it, so it starts that much early to be at full shift by the stretch probed
                    const double run0 = c0 - lead - radius * std::tan( angles[i] / 2.0 );
                    const double run1 = c1 + lead + radius * std::tan( angles[o] / 2.0 );

                    if( run0 <= 0.0 || run1 >= total )
                        continue;

                    const double a = rampEnd( run0, shift, angles[i], -1.0 );
                    const double b = rampEnd( run1, shift, angles[o], 1.0 );

                    if( a < 0.0 || b < 0.0 )
                        continue;

                    std::vector<VECTOR2D> pts = detour( a, run0, run1, b, shift, false );

                    // Sharpening a corner would fold lanes: not even worth a trial
                    if( pts.size() >= 2 && sharpCorners( pts, radius ) > sharp )
                        pts = detour( a, run0, run1, b, shift, true );

                    if( pts.size() < 2 || sharpCorners( pts, radius ) > sharp )
                        continue;

                    trial = std::move( pts );
                    leave = a;
                    rejoin = b;
                }
            }

            if( !trial.empty() )
                break;
        }

        if( trial.empty() )
            continue;

        aTrials++;
        tried = true;
        aShape( trial );

        // Kept when it passes what it was for, sharpens nothing, and nothing blocked on both
        // layers is left anywhere along it (it would lie on the detour's own bends)
        bool clean = countProblems( PROBLEM_KIND::BLOCKED_BOTH ) <= both - aSpans
                     && countProblems( PROBLEM_KIND::CORNER ) <= corners;

        const std::vector<double> trialCum = arclengths( trial );
        const VECTOR2D            from = pointOn( leave, nullptr );
        const VECTOR2D            to = pointOn( rejoin, nullptr );
        const double              lo = arclengthOf( trial, trialCum, from ) - radius;
        const double              hi = arclengthOf( trial, trialCum, to ) + radius;

        for( const PROBLEM& problem : m_problems )
        {
            if( !clean || problem.m_kind != PROBLEM_KIND::BLOCKED_BOTH )
                continue;

            const VECTOR2D p = pointAt( ( problem.m_s0 + problem.m_s1 ) / 2.0, 0.0 );
            const double   along = arclengthOf( trial, trialCum, p );

            if( along > lo && along < hi )
                clean = false;
        }


        if( clean )
        {
            aSpine = std::move( trial );
            m_deflections.push_back( { toGrid( from ), toGrid( to ), shift } );
            return true;
        }
    }

    // A failed trial left its geometry behind
    if( tried )
        aShape( aSpine );

    return false;
}


bool BRAID_BUNDLE::shiftBlockedBoth( double aS0, double aS1, double aShift )
{
    const double coarse = std::max( m_step, PROBE_CELL_PITCHES * m_pitch );

    aS0 = std::max( 0.0, aS0 );
    aS1 = std::min( m_length, aS1 );

    // Cells cut at the rounded spine's vertices and at fixed steps along each segment's line,
    // as probeObstacles cuts them
    std::vector<double> cuts = { aS0, aS1 };
    std::vector<double> line;

    for( size_t j = 0; j + 1 < m_cum.size(); j++ )
    {
        if( m_cum[j + 1] <= aS0 || m_cum[j] >= aS1 )
            continue;

        if( m_cum[j] > aS0 )
            cuts.push_back( m_cum[j] );

        line.clear();
        lineBounds( m_path[j], m_tangent[j], m_cum[j + 1] - m_cum[j], coarse, line );

        for( double d : line )
        {
            if( m_cum[j] + d > aS0 && m_cum[j] + d < aS1 )
                cuts.push_back( m_cum[j] + d );
        }
    }

    std::sort( cuts.begin(), cuts.end() );

    // Cell by cell, as probeObstacles does: blocked on both layers within one cell.  Every
    // lane and half lane, every copper, as in the body.
    for( size_t c = 0; c + 1 < cuts.size(); c++ )
    {
        if( cuts[c + 1] - cuts[c] < S_EPSILON )
            continue;

        bool front = false;
        bool back = false;

        for( int half = 0; half <= 2 * ( m_lanes - 1 ); half++ )
        {
            const double offset = offsetOf( half / 2.0 ) + aShift;
            const SEG    seg( PointAt( cuts[c], offset ), PointAt( cuts[c + 1], offset ) );

            if( !front )
            {
                m_probes++;
                front = m_params.m_trackBlocked( seg, m_params.m_frontLayer, -1 );
            }

            if( !back )
            {
                m_probes++;
                back = m_params.m_trackBlocked( seg, m_params.m_backLayer, -1 );
            }

            if( front && back )
                return true;
        }
    }

    return false;
}


void BRAID_BUNDLE::probeObstacles()
{
    m_blockedFront.clear();
    m_blockedBack.clear();

    if( !m_params.m_trackBlocked )
        return;

    // Cell bounds: every vertex of the rounded spine, so each cell lies on one straight segment
    // and its probes are exact chords of the lanes; the runway ends, where the probes change
    // from per-net to every-copper; and a coarse step in between, cut at fixed steps along
    // each segment's line so an unmoved stretch probes the same cells as last time.  The
    // probes run along the lanes, so a coarse cell cannot miss anything; the bisection only
    // sharpens the ends.
    const double coarse = std::max( m_step, PROBE_CELL_PITCHES * m_pitch );
    std::vector<double> bounds = m_cum;
    std::vector<double> cuts;

    bounds.push_back( std::clamp( m_runway, 0.0, m_length ) );
    bounds.push_back( std::clamp( m_length - m_runway, 0.0, m_length ) );

    for( size_t j = 0; j + 1 < m_cum.size(); j++ )
    {
        cuts.clear();
        lineBounds( m_path[j], m_tangent[j], m_cum[j + 1] - m_cum[j], coarse, cuts );

        for( double d : cuts )
            bounds.push_back( m_cum[j] + d );
    }

    std::sort( bounds.begin(), bounds.end() );

    std::vector<double> cells;

    for( double b : bounds )
    {
        if( cells.empty() || b - cells.back() > S_EPSILON )
            cells.push_back( b );
    }

    for( int layer : { m_params.m_frontLayer, m_params.m_backLayer } )
    {
        std::vector<SPAN>& out = ( layer == m_params.m_backLayer ) ? m_blockedBack
                                                                     : m_blockedFront;

        auto mark =
                [&]( double aA, double aB )
                {
                    if( !out.empty() && aA - out.back().m_s1 < S_EPSILON )
                        out.back().m_s1 = aB;
                    else
                        out.push_back( { aA, aB } );
                };

        std::function<bool( double, double )> refine =
                [&]( double aA, double aB ) -> bool
                {
                    if( !cellBlocked( aA, aB, layer ) )
                        return false;

                    if( aB - aA <= m_step )
                    {
                        mark( aA, aB );
                        return true;
                    }

                    double mid = ( aA + aB ) / 2.0;
                    bool   hit = refine( aA, mid );

                    hit |= refine( mid, aB );

                    // Rounding the halves to the grid can lose a grazing hit: keep the whole cell
                    if( !hit )
                        mark( aA, aB );

                    return true;
                };

        for( size_t i = 0; i + 1 < cells.size(); i++ )
            refine( cells[i], cells[i + 1] );
    }
}


bool BRAID_BUNDLE::cellBlocked( double aA, double aB, int aLayer )
{
    auto probe =
            [&]( double aOffset, int aNet )
            {
                m_probes++;
                return m_params.m_trackBlocked( SEG( PointAt( aA, aOffset ), PointAt( aB, aOffset ) ),
                                                aLayer, aNet );
            };

    // In the runways the lanes hold still and each carries a known net
    const std::vector<int>* riders = nullptr;

    if( aB <= m_runway + S_EPSILON )
        riders = &m_plan->StartOrder();
    else if( aA >= m_length - m_runway - S_EPSILON )
        riders = &m_plan->Orders().back();

    if( riders )
    {
        for( int lane = 0; lane < m_lanes; lane++ )
        {
            if( probe( offsetOf( lane ), ( *riders )[lane] ) )
                return true;
        }

        return false;
    }

    // In the body any net may ride any lane, and lanes move inside stage windows: every lane
    // and half lane, every copper
    for( int half = 0; half <= 2 * ( m_lanes - 1 ); half++ )
    {
        if( probe( offsetOf( half / 2.0 ), -1 ) )
            return true;
    }

    return false;
}


bool BRAID_BUNDLE::viaSpotOk( double aS, const std::vector<std::pair<double, int>>& aLanes ) const
{
    if( !m_params.m_viaBlocked )
        return true;

    for( const auto& [offset, net] : aLanes )
    {
        m_probes++;

        if( m_params.m_viaBlocked( PointAt( aS, offset ), net ) )
            return false;
    }

    return true;
}


void BRAID_BUNDLE::findUnderpasses()
{
    m_underpasses.clear();

    // A via reaches further than a lane-width track: start looking for its spot this far out
    const double margin = std::max( 0.0, ( m_params.m_viaDiameter - m_params.m_trackWidth ) / 2.0 );
    std::vector<std::pair<double, int>> lanes;

    for( int lane = 0; lane < m_lanes; lane++ )
        lanes.emplace_back( offsetOf( lane ), -1 );

    // Walk from aFrom in aDir to the first spot where every lane's via is clear.  It must not
    // be blocked on either layer, and the run to it is on the back layer, so the walk gives up
    // at back-layer copper.
    auto search =
            [&]( double aFrom, double aDir, double& aSpot )
            {
                for( double s = aFrom; s > 0.0 && s < m_length; s += aDir * m_step )
                {
                    if( overlaps( m_blockedBack, s, s ) )
                        return false;

                    if( overlaps( m_blockedFront, s, s ) )
                        continue;

                    if( viaSpotOk( s, lanes ) )
                    {
                        aSpot = s;
                        return true;
                    }
                }

                return false;
            };

    for( const SPAN& front : m_blockedFront )
    {
        // Already inside the underpass before
        if( !m_underpasses.empty() && front.m_s1 <= m_underpasses.back().m_s1 )
            continue;

        bool both = false;

        for( const SPAN& back : m_blockedBack )
        {
            double a = std::max( front.m_s0, back.m_s0 );
            double b = std::min( front.m_s1, back.m_s1 );

            if( a <= b )
            {
                addProblem( PROBLEM_KIND::BLOCKED_BOTH, a, b );
                both = true;
            }
        }

        if( both )
            continue;

        double dive = 0.0;
        double surface = 0.0;

        if( !search( front.m_s0 - margin, -1.0, dive )
            || !search( front.m_s1 + margin, 1.0, surface ) )
        {
            addProblem( PROBLEM_KIND::NO_VIA_SPOT, front.m_s0, front.m_s1 );
            continue;
        }

        if( !m_underpasses.empty() && dive < m_underpasses.back().m_s1 + m_pitch
            && !overlaps( m_blockedBack, m_underpasses.back().m_s1, dive ) )
        {
            m_underpasses.back().m_s1 = std::max( m_underpasses.back().m_s1, surface );
        }
        else
        {
            m_underpasses.push_back( { dive, surface } );
        }
    }
}


void BRAID_BUNDLE::layoutWindows()
{
    m_windows.clear();
    m_baseWindows.clear();
    m_straights.clear();

    const int stages = m_plan->StageCount();

    if( stages == 0 )
        return;

    const double pitch = m_pitch;
    const double spacing = m_params.m_trackWidth + m_params.m_clearance;
    const double begin = m_runway + pitch;
    const double end = m_length - m_runway - pitch;
    const double gap = pitch;

    // Two lanes a pitch apart, both sloped at most m, stay pitch / sqrt( 1 + m^2 ) apart.  Keep
    // that above track width plus clearance, with a tenth to spare.  Smoothstep's steepest
    // slope is 1.5 times the average, so the motion length follows from the largest shift.
    double ratio = pitch / std::max( 1.0, spacing );
    double slope = 0.9 * std::sqrt( std::max( 1e-6, ratio * ratio - 1.0 ) );

    std::vector<double> motion;

    for( int k = 0; k < stages; k++ )
    {
        int shift = 0;

        for( int net : m_plan->StartOrder() )
            shift = std::max( shift, std::abs( m_plan->LaneAt( net, k + 1 )
                                               - m_plan->LaneAt( net, k ) ) );

        motion.push_back( std::max( pitch, 1.5 * shift * pitch / slope ) );
    }

    // Straight stretches of the rounded spine: a window on a straight keeps lane-space
    // distances true distances
    for( size_t j = 0; j < m_onArc.size(); j++ )
    {
        if( m_onArc[j] )
            continue;

        if( !m_straights.empty() && std::abs( m_straights.back().m_s1 - m_cum[j] ) < S_EPSILON )
            m_straights.back().m_s1 = m_cum[j + 1];
        else
            m_straights.push_back( { m_cum[j], m_cum[j + 1] } );
    }

    // Right before an underpass first, so diving groups stay down through it; then plain
    // first fit.  The user's nudges go from there; a request with no legal answer at all
    // leaves the windows where the layout put them.
    if( placeWindows( motion, true )
        || ( !m_underpasses.empty() && placeWindows( motion, false ) ) )
    {
        m_baseWindows = m_windows;

        bool nudged = false;

        for( double nudge : m_params.m_stageNudges )
            nudged |= nudge != 0.0;

        if( nudged && !nudgeWindows() )
            m_windows = m_baseWindows;

        return;
    }

    // They do not fit: lay them out back to back over the whole body, squeezing the motion
    // evenly.  Spacing is no longer promised, nor are the obstacles kept clear.
    addProblem( PROBLEM_KIND::SQUEEZED, begin, std::max( begin, end ) );
    m_windows.clear();

    double total = 0.0;

    for( double m : motion )
        total += m;

    double room = end - begin - stages * 2.0 * m_lead - ( stages - 1 ) * gap;
    double squeeze = room > 0.0 ? std::min( 1.0, room / total ) : 0.0;

    double cursor = begin;

    for( int k = 0; k < stages; k++ )
    {
        double length = 2.0 * m_lead + std::max( motion[k] * squeeze, 0.25 * pitch );
        m_windows.push_back( { k, cursor, cursor + length } );
        cursor += length + gap;
    }

    // Squeezed windows promise nothing; they take no nudges
    m_baseWindows = m_windows;
}


bool BRAID_BUNDLE::nudgeWindows()
{
    const std::vector<WINDOW>& base = m_baseWindows;
    const int                  stages = (int) base.size();
    const double               gap = m_pitch;
    const double               end = m_length - m_runway - m_pitch;

    auto nudgeOf =
            [&]( int aStage )
            {
                return aStage < (int) m_params.m_stageNudges.size()
                               ? m_params.m_stageNudges[aStage] : 0.0;
            };

    // The legal window start in [aLo, aHi] nearest aTarget: the asked-for spot itself when
    // legal, else outward a step at a time, the asked-for direction first on a tie
    auto nearest =
            [&]( int aStage, double aTarget, double aLength, double aLo, double aHi )
            {
                const double from = std::clamp( aTarget, aLo, aHi );
                const double dir = aTarget >= from ? 1.0 : -1.0;

                if( windowFrom( aStage, from, aLength ) == from )
                    return from;

                for( double d = m_step; from - d >= aLo - S_EPSILON || from + d <= aHi + S_EPSILON;
                     d += m_step )
                {
                    for( double s : { from + dir * d, from - dir * d } )
                    {
                        if( s < aLo - S_EPSILON || s > aHi + S_EPSILON )
                            continue;

                        s = std::clamp( s, aLo, aHi );

                        if( windowFrom( aStage, s, aLength ) == s )
                            return s;
                    }
                }

                return -1.0;
            };

    // Room the stages after each one need at the least, packed back to back
    std::vector<double> after( stages + 1, 0.0 );

    for( int k = stages - 1; k >= 0; k-- )
        after[k] = after[k + 1] + ( base[k].m_s1 - base[k].m_s0 ) + gap;

    std::vector<WINDOW> placed;
    double              cursor = m_runway + m_pitch;

    for( int k = 0; k < stages; k++ )
    {
        const double length = base[k].m_s1 - base[k].m_s0;
        const double target = base[k].m_s0 + nudgeOf( k );
        const double lo = cursor;
        const double hi = end - after[k + 1] - length;

        // A window stops at the next one's spot rather than shove it along; only when there
        // is no legal spot short of it does it go past and the next one give way
        double stop = hi;

        if( k + 1 < stages )
            stop = std::min( hi, base[k + 1].m_s0 + nudgeOf( k + 1 ) - gap - length );

        double at = -1.0;

        if( stop >= lo )
            at = nearest( k, target, length, lo, stop );

        if( at < 0.0 && hi > stop && hi >= lo )
            at = nearest( k, target, length, std::max( lo, stop ), hi );

        if( at < 0.0 )
            return false;

        placed.push_back( { k, at, at + length } );
        cursor = at + length + gap;
    }

    m_windows = std::move( placed );
    return true;
}


double BRAID_BUNDLE::windowFrom( int aStage, double aS0, double aLength ) const
{
    const double never = std::numeric_limits<double>::max();
    const double s1 = aS0 + aLength;
    const double gap = m_pitch;

    // On one straight, or the next straight's start
    bool onStraight = false;

    for( const SPAN& straight : m_straights )
    {
        if( straight.m_s0 <= aS0 + S_EPSILON && aS0 < straight.m_s1 )
        {
            onStraight = s1 <= straight.m_s1 + S_EPSILON;
            break;
        }
    }

    if( !onStraight )
    {
        for( const SPAN& straight : m_straights )
        {
            if( straight.m_s0 > aS0 + S_EPSILON )
                return straight.m_s0;
        }

        return never;
    }

    // Clear of everything blocked on either layer, and a gap clear of the underpasses
    double past = aS0;

    for( const std::vector<SPAN>* spans : { &m_blockedFront, &m_blockedBack } )
    {
        for( const SPAN& span : *spans )
        {
            if( span.m_s0 <= s1 && span.m_s1 >= aS0 )
                past = std::max( past, span.m_s1 + m_step );
        }
    }

    for( const SPAN& under : m_underpasses )
    {
        if( under.m_s0 - gap < s1 && under.m_s1 + gap > aS0 )
            past = std::max( past, under.m_s1 + gap );
    }

    if( past > aS0 )
        return past;

    // The diving group's vias at both ends
    std::vector<std::pair<double, int>> before;
    std::vector<std::pair<double, int>> after;

    for( int net : m_plan->StageNets( aStage ) )
    {
        before.emplace_back( offsetOf( m_plan->LaneAt( net, aStage ) ), net );
        after.emplace_back( offsetOf( m_plan->LaneAt( net, aStage + 1 ) ), net );
    }

    if( !viaSpotOk( aS0, before ) || !viaSpotOk( s1, after ) )
        return aS0 + m_step;

    return aS0;
}


bool BRAID_BUNDLE::placeWindows( const std::vector<double>& aMotion, bool aBeforeUnderpasses )
{
    m_windows.clear();

    const double end = m_length - m_runway - m_pitch;
    const double gap = m_pitch;
    const double slide = ( MERGE_PITCHES - 1.0 ) * m_pitch;
    double       cursor = m_runway + m_pitch;

    for( int k = 0; k < (int) aMotion.size(); k++ )
    {
        const double length = 2.0 * m_lead + aMotion[k];
        double       at = -1.0;

        if( aBeforeUnderpasses )
        {
            // The first underpass with room before it: end the window a gap short of it, or
            // a little earlier, close enough that the diving group's stretches merge
            for( const SPAN& under : m_underpasses )
            {
                double s0 = under.m_s0 - gap - length;

                if( s0 < cursor )
                    continue;

                for( double s = s0; s >= cursor && s >= s0 - slide && at < 0.0; s -= m_step )
                {
                    if( windowFrom( k, s, length ) == s )
                        at = s;
                }

                break;
            }
        }

        for( double s = cursor; at < 0.0 && s + length <= end; )
        {
            double next = windowFrom( k, s, length );

            if( next == s )
                at = s;
            else
                s = next;
        }

        if( at < 0.0 )
            return false;

        m_windows.push_back( { k, at, at + length } );
        cursor = at + length + gap;
    }

    return true;
}


std::vector<BRAID_BUNDLE::SPAN> BRAID_BUNDLE::backSpansOf( int aNet ) const
{
    std::vector<SPAN> mine;

    for( const WINDOW& w : m_windows )
    {
        const std::vector<int>& divers = m_plan->StageNets( w.m_stage );

        if( std::find( divers.begin(), divers.end(), aNet ) != divers.end() )
            mine.push_back( { w.m_s0, w.m_s1 } );
    }

    for( const SPAN& under : m_underpasses )
        mine.push_back( under );

    std::sort( mine.begin(), mine.end(),
               []( const SPAN& aA, const SPAN& aB )
               {
                   return aA.m_s0 < aB.m_s0;
               } );

    // Stretches that nearly touch merge, saving two vias, when the back layer is open between
    // them and no other stage moves its group through the gap
    std::vector<SPAN> merged;

    for( const SPAN& span : mine )
    {
        if( !merged.empty() )
        {
            SPAN&  last = merged.back();
            double a = last.m_s1;
            double b = span.m_s0;
            bool   join = b - a < MERGE_PITCHES * m_pitch && !overlaps( m_blockedBack, a, b );

            for( const WINDOW& w : m_windows )
            {
                if( w.m_s0 < b && w.m_s1 > a )
                    join = false;
            }

            if( join )
            {
                last.m_s1 = std::max( last.m_s1, span.m_s1 );
                continue;
            }
        }

        merged.push_back( span );
    }

    return merged;
}


VECTOR2I BRAID_BUNDLE::LanePoint( int aNet, double aS ) const
{
    if( !m_valid )
        return VECTOR2I();

    return toGrid( pointAt( aS, offsetOf( laneAt( aNet, aS ) ) ) );
}


bool BRAID_BUNDLE::DiveAt( int aNet, VECTOR2I& aPos, double& aS ) const
{
    if( !m_valid )
        return false;

    const RUN* run = RunOf( aNet );

    if( !run )
        return false;

    for( const WINDOW& w : m_windows )
    {
        const std::vector<int>& divers = m_plan->StageNets( w.m_stage );

        if( std::find( divers.begin(), divers.end(), aNet ) == divers.end() )
            continue;

        for( const SPAN& span : run->m_backSpans )
        {
            if( span.m_s0 <= w.m_s0 + S_EPSILON && w.m_s0 <= span.m_s1 + S_EPSILON )
            {
                aS = span.m_s0;
                aPos = LanePoint( aNet, span.m_s0 );
                return true;
            }
        }
    }

    return false;
}


double BRAID_BUNDLE::offsetOf( double aLane ) const
{
    return ( aLane - ( m_lanes - 1 ) / 2.0 ) * m_pitch;
}


double BRAID_BUNDLE::laneAt( int aNet, double aS ) const
{
    double lane = m_plan->LaneAt( aNet, 0 );

    for( const WINDOW& w : m_windows )
    {
        double a = m_plan->LaneAt( aNet, w.m_stage );
        double b = m_plan->LaneAt( aNet, w.m_stage + 1 );
        double m0 = w.m_s0 + m_lead;
        double m1 = w.m_s1 - m_lead;

        if( aS <= m0 )
            return a;

        if( aS < m1 )
            return a + ( b - a ) * smoothstep( ( aS - m0 ) / ( m1 - m0 ) );

        lane = b;
    }

    return lane;
}


VECTOR2D BRAID_BUNDLE::vertexAt( int aVertex, double aOffset ) const
{
    const int last = (int) m_path.size() - 1;

    if( aVertex <= 0 )
        return m_path.front() + m_normal.front() * aOffset;

    if( aVertex >= last )
        return m_path.back() + m_normal.back() * aOffset;

    // The miter: the exact corner of the two offset segments
    const VECTOR2D& n0 = m_normal[aVertex - 1];
    const VECTOR2D& n1 = m_normal[aVertex];
    VECTOR2D        miter = ( n0 + n1 ) / ( 1.0 + n0.Dot( n1 ) );

    return m_path[aVertex] + miter * aOffset;
}


VECTOR2D BRAID_BUNDLE::pointAt( double aS, double aOffset ) const
{
    const int segs = (int) m_tangent.size();
    int       j = (int) ( std::upper_bound( m_cum.begin(), m_cum.end(), aS ) - m_cum.begin() ) - 1;

    j = std::clamp( j, 0, segs - 1 );

    if( std::abs( aS - m_cum[j] ) < S_EPSILON )
        return vertexAt( j, aOffset );

    if( std::abs( aS - m_cum[j + 1] ) < S_EPSILON )
        return vertexAt( j + 1, aOffset );

    // Past either end the spine runs on straight
    return m_path[j] + m_tangent[j] * ( aS - m_cum[j] ) + m_normal[j] * aOffset;
}


void BRAID_BUNDLE::buildRuns( const std::vector<PAD_END>& aStart,
                              const std::vector<PAD_END>& aEnd )
{
    m_runs.clear();

    // Every net samples the same arclengths: the spine's vertices, the window bounds and the
    // motion inside each window.  Shared samples keep the sampled lanes a blend of the same
    // two orders, so they cannot cross between samples either.
    std::vector<double> samples = { 0.0, m_length };

    for( size_t j = 1; j + 1 < m_cum.size(); j++ )
        samples.push_back( m_cum[j] );

    for( const SPAN& under : m_underpasses )
    {
        samples.push_back( under.m_s0 );
        samples.push_back( under.m_s1 );
    }

    for( const WINDOW& w : m_windows )
    {
        double m0 = w.m_s0 + m_lead;
        double m1 = w.m_s1 - m_lead;
        int    steps = std::clamp( (int) std::ceil( ( m1 - m0 ) / ( m_pitch / 2.0 ) ), 8, 64 );

        samples.push_back( w.m_s0 );
        samples.push_back( w.m_s1 );

        for( int k = 0; k <= steps; k++ )
            samples.push_back( m0 + ( m1 - m0 ) * k / steps );
    }

    std::sort( samples.begin(), samples.end() );

    std::vector<double> unique;

    for( double s : samples )
    {
        if( unique.empty() || s - unique.back() > S_EPSILON )
            unique.push_back( s );
    }

    samples = std::move( unique );

    auto padOf =
            []( const std::vector<PAD_END>& aPads, int aNet )
            {
                for( const PAD_END& pad : aPads )
                {
                    if( pad.m_net == aNet )
                        return pad.m_pos;
                }

                return VECTOR2I();
            };

    for( int net : m_plan->StartOrder() )
    {
        RUN run;
        run.m_net = net;
        run.m_startPad = padOf( aStart, net );
        run.m_endPad = padOf( aEnd, net );

        auto lanePoint =
                [&]( double aS )
                {
                    return toGrid( pointAt( aS, offsetOf( laneAt( net, aS ) ) ) );
                };

        auto stretch =
                [&]( double aA, double aB )
                {
                    std::vector<VECTOR2I> pts = { lanePoint( aA ) };

                    for( double s : samples )
                    {
                        if( s > aA + S_EPSILON && s < aB - S_EPSILON )
                            pts.push_back( lanePoint( s ) );
                    }

                    pts.push_back( lanePoint( aB ) );
                    return simplify( pts );
                };

        // The stretches on each layer: front, back, front, ... from the net's back spans
        std::vector<std::pair<double, double>> spans;
        double                                 cursor = 0.0;

        run.m_backSpans = backSpansOf( net );

        for( const SPAN& back : run.m_backSpans )
        {
            spans.emplace_back( cursor, back.m_s0 );
            spans.emplace_back( back.m_s0, back.m_s1 );
            cursor = back.m_s1;
        }

        spans.emplace_back( cursor, m_length );

        run.m_bodyStart = lanePoint( 0.0 );
        run.m_bodyEnd = lanePoint( m_length );

        for( size_t i = 0; i < spans.size(); i++ )
        {
            std::vector<VECTOR2I> pts = stretch( spans[i].first, spans[i].second );

            if( i == 0 && pts.front() != run.m_startPad )
                pts.insert( pts.begin(), run.m_startPad );

            if( i + 1 == spans.size() && pts.back() != run.m_endPad )
                pts.push_back( run.m_endPad );

            // A pad in line with its lane merges into it
            pts = simplify( pts );

            if( i > 0 )
            {
                PIECE via;
                via.m_kind = PIECE_KIND::VIA;
                via.m_pos = pts.front();
                run.m_pieces.push_back( via );
            }

            PIECE track;
            track.m_kind = PIECE_KIND::TRACK;
            track.m_layer = ( i % 2 == 1 ) ? m_params.m_backLayer : m_params.m_frontLayer;
            track.m_line = chainOf( pts );
            run.m_pieces.push_back( track );
        }

        m_runs.push_back( std::move( run ) );
    }
}

} // namespace PNS
