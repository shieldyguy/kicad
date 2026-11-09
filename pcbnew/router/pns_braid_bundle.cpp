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
        m_lead( 0.0 )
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
    m_plan = std::make_unique<BRAID_PLAN>( startOrder, targetOrder, std::map<int, double>() );

    if( !m_plan->IsValid() )
    {
        m_plan.reset();
        return;
    }

    const int width = m_params.m_trackWidth;
    const int clearance = m_params.m_clearance;

    m_lanes = (int) startOrder.size();

    // Every lane is wide enough for a via beside its neighbour's track or via.  Wasteful but
    // safe; tightening the pitch and staggering vias belong to milestone 4's corridor work.
    if( m_plan->StageCount() > 0 )
        m_pitch = m_params.m_viaDiameter + clearance + PITCH_HEADROOM;
    else
        m_pitch = width + clearance + PITCH_HEADROOM;

    // Keeps the motion in a stage window clear of the window's vias
    m_lead = m_params.m_viaDiameter / 2.0 + width / 2.0 + clearance + PITCH_HEADROOM;

    // The innermost lane keeps a pitch of radius, so no offset folds
    double halfSpan = ( m_lanes - 1 ) / 2.0 * m_pitch;
    m_radius = halfSpan + m_pitch;
    m_fits = true;

    roundSpine( spine );

    m_length = m_cum.back();
    m_runway = std::max( 2.0 * m_pitch, halfSpan );

    layoutWindows();
    buildRuns( aStart, aEnd );

    m_valid = true;
}


void BRAID_BUNDLE::roundSpine( const std::vector<VECTOR2D>& aSpine )
{
    m_path = { aSpine.front() };
    m_onArc.clear();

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
            m_fits = false;
            continue;
        }

        double radius = m_radius;
        double tangent = radius * std::tan( theta / 2.0 );

        if( tangent > avail )
        {
            tangent = avail;
            radius = tangent / std::tan( theta / 2.0 );
            m_fits = false;
        }

        VECTOR2D a = aSpine[i] - tin * tangent;
        VECTOR2D b = aSpine[i] + tout * tangent;
        VECTOR2D centre = a + leftNormal( tin ) * ( side * radius );
        int      steps = std::max( 1, (int) std::ceil( theta / ARC_STEP ) );

        append( a, false );

        for( int k = 1; k < steps; k++ )
            append( centre + rotate( a - centre, side * theta * k / steps ), true );

        append( b, true );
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


void BRAID_BUNDLE::layoutWindows()
{
    m_windows.clear();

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
    std::vector<std::pair<double, double>> straights;

    for( size_t j = 0; j < m_onArc.size(); j++ )
    {
        if( m_onArc[j] )
            continue;

        if( !straights.empty() && std::abs( straights.back().second - m_cum[j] ) < S_EPSILON )
            straights.back().second = m_cum[j + 1];
        else
            straights.emplace_back( m_cum[j], m_cum[j + 1] );
    }

    // First fit, one after another
    double cursor = begin;
    bool   placed = true;

    for( int k = 0; k < stages && placed; k++ )
    {
        double length = 2.0 * m_lead + motion[k];
        placed = false;

        for( const auto& [a, b] : straights )
        {
            double s0 = std::max( cursor, a );

            if( s0 + length <= b )
            {
                m_windows.push_back( { k, s0, s0 + length } );
                cursor = s0 + length + gap;
                placed = true;
                break;
            }
        }
    }

    if( placed && m_windows.back().m_s1 <= end )
        return;

    // They do not fit: lay them out back to back over the whole body, squeezing the motion
    // evenly.  Spacing is no longer promised.
    m_fits = false;
    m_windows.clear();

    double total = 0.0;

    for( double m : motion )
        total += m;

    double room = end - begin - stages * 2.0 * m_lead - ( stages - 1 ) * gap;
    double squeeze = room > 0.0 ? std::min( 1.0, room / total ) : 0.0;

    cursor = begin;

    for( int k = 0; k < stages; k++ )
    {
        double length = 2.0 * m_lead + std::max( motion[k] * squeeze, 0.25 * pitch );
        m_windows.push_back( { k, cursor, cursor + length } );
        cursor += length + gap;
    }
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

        // The stretches on each layer: front, then back through the net's stage, then front
        std::vector<std::pair<double, double>> spans;
        const WINDOW* dive = nullptr;

        for( const WINDOW& w : m_windows )
        {
            const std::vector<int>& divers = m_plan->StageNets( w.m_stage );

            if( std::find( divers.begin(), divers.end(), net ) != divers.end() )
                dive = &w;
        }

        if( dive )
            spans = { { 0.0, dive->m_s0 }, { dive->m_s0, dive->m_s1 }, { dive->m_s1, m_length } };
        else
            spans = { { 0.0, m_length } };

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
            track.m_layer = ( i == 1 ) ? m_params.m_backLayer : m_params.m_frontLayer;
            track.m_line = chainOf( pts );
            run.m_pieces.push_back( track );
        }

        m_runs.push_back( std::move( run ) );
    }
}

} // namespace PNS
