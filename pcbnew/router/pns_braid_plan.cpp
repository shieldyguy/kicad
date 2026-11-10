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

#include "pns_braid_plan.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>

namespace PNS {

std::vector<std::vector<int>> BRAID_PLAN::WholePairs( const std::vector<std::vector<int>>& aGroups,
                                                      const std::vector<std::pair<int, int>>& aPairs )
{
    std::vector<std::vector<int>> out = aGroups;

    for( const auto& [p, n] : aPairs )
    {
        int at = -1;

        for( int g = 0; g < (int) out.size() && at < 0; g++ )
        {
            if( std::count( out[g].begin(), out[g].end(), p )
                || std::count( out[g].begin(), out[g].end(), n ) )
            {
                at = g;
            }
        }

        if( at < 0 )
            continue;

        for( int g = 0; g < (int) out.size(); g++ )
        {
            if( g == at )
                continue;

            out[g].erase( std::remove_if( out[g].begin(), out[g].end(),
                                          [&]( int aNet ) { return aNet == p || aNet == n; } ),
                          out[g].end() );
        }

        for( int net : { p, n } )
        {
            if( !std::count( out[at].begin(), out[at].end(), net ) )
                out[at].push_back( net );
        }
    }

    out.erase( std::remove_if( out.begin(), out.end(),
                               []( const std::vector<int>& aG ) { return aG.empty(); } ),
               out.end() );
    return out;
}


BRAID_PLAN::BRAID_PLAN( const std::vector<int>& aStartOrder,
                        const std::vector<int>& aTargetOrder, const std::map<int, double>& aDue,
                        const std::optional<std::vector<std::vector<int>>>& aGroups,
                        const std::vector<std::pair<int, int>>& aPairs ) :
        m_valid( false ),
        m_handMade( false ),
        m_start( aStartOrder ),
        m_target( aTargetOrder ),
        m_due( aDue )
{
    for( int i = 0; i < (int) m_start.size(); i++ )
        m_startLane[m_start[i]] = i;

    for( int i = 0; i < (int) m_target.size(); i++ )
        m_rank[m_target[i]] = i;

    m_valid = m_startLane.size() == m_start.size() && m_rank.size() == m_target.size()
              && m_start.size() == m_target.size();

    for( int net : m_start )
    {
        if( !m_rank.count( net ) )
            m_valid = false;
    }

    if( !m_valid )
        return;

    // Pairs that can be one unit: neighbours in both orders, in the same order
    for( const auto& [p, n] : aPairs )
    {
        if( !m_startLane.count( p ) || !m_startLane.count( n ) )
            continue;

        const int ds = m_startLane[n] - m_startLane[p];
        const int dt = m_rank[n] - m_rank[p];

        if( std::abs( ds ) == 1 && ds == dt )
            m_pairsKept.emplace_back( p, n );
    }

    std::optional<std::vector<std::vector<int>>> handMade = aGroups;

    if( handMade && !m_pairsKept.empty() )
        handMade = WholePairs( *handMade, m_pairsKept );

    m_handMade = handMade && ValidGroups( *handMade, m_start, m_target );

    if( m_handMade )
    {
        m_groups = *handMade;
    }
    else if( !m_pairsKept.empty() )
    {
        // Each kept pair one net (its first in start order): the automatic groups for those
        // orders, each pair's other net put back beside it
        std::map<int, int> partner;

        for( const auto& [p, n] : m_pairsKept )
        {
            const bool pFirst = m_startLane[p] < m_startLane[n];
            partner[pFirst ? p : n] = pFirst ? n : p;
        }

        std::set<int> second;

        for( const auto& [first, other] : partner )
            second.insert( other );

        std::vector<int>      start;
        std::vector<int>      target;
        std::map<int, double> due;

        for( int net : m_start )
        {
            if( !second.count( net ) )
                start.push_back( net );
        }

        for( int net : m_target )
        {
            if( !second.count( net ) )
                target.push_back( net );
        }

        for( const auto& [net, d] : aDue )
        {
            const auto it = std::find_if( partner.begin(), partner.end(),
                                          [&]( const auto& aP ) { return aP.second == net; } );
            const int  unit = it != partner.end() ? it->first : net;
            auto       known = due.find( unit );

            due[unit] = known == due.end() ? d : std::min( known->second, d );
        }

        BRAID_PLAN units( start, target, due );

        m_groups = units.Groups();

        for( std::vector<int>& g : m_groups )
        {
            const std::vector<int> members = g;

            for( int net : members )
            {
                if( partner.count( net ) )
                    g.push_back( partner[net] );
            }
        }

        // The expanded groups are a valid partition (each pair keeps its place in both
        // orders); should they not be, the plan of before
        if( !ValidGroups( m_groups, m_start, m_target ) )
        {
            m_groups = autoGroups();
            m_pairsKept.clear();
        }
    }
    else
    {
        m_groups = autoGroups();
    }

    for( std::vector<int>& g : m_groups )
    {
        std::sort( g.begin(), g.end(),
                   [&]( int a, int b )
                   {
                       return startLane( a ) < startLane( b );
                   } );
    }

    std::set<int> settled( m_start.begin(), m_start.end() );

    for( const std::vector<int>& g : m_groups )
    {
        for( int net : g )
            settled.erase( net );
    }

    for( int net : m_start )
    {
        if( settled.count( net ) )
            m_kept.push_back( net );
    }

    // Groups whose nets leave the bundle soonest go first.
    auto due =
            [&]( const std::vector<int>& g )
            {
                double d = std::numeric_limits<double>::infinity();

                for( int net : g )
                {
                    auto it = aDue.find( net );

                    if( it != aDue.end() )
                        d = std::min( d, it->second );
                }

                return d;
            };

    std::vector<double> groupDue;

    for( int i = 0; i < (int) m_groups.size(); i++ )
    {
        m_stageOrder.push_back( i );
        groupDue.push_back( due( m_groups[i] ) );
    }

    std::stable_sort( m_stageOrder.begin(), m_stageOrder.end(),
                      [&]( int a, int b )
                      {
                          return groupDue[a] < groupDue[b];
                      } );

    // Lane order before and after each stage.  The group's nets go in by rank, each just
    // after the last settled or same-group net that ranks below it.
    m_orders.push_back( m_start );

    for( int gi : m_stageOrder )
    {
        const std::vector<int>& g = m_groups[gi];
        std::set<int>           inG( g.begin(), g.end() );
        std::vector<int>        cur;

        for( int net : m_orders.back() )
        {
            if( !inG.count( net ) )
                cur.push_back( net );
        }

        std::vector<int> byRank = g;

        std::sort( byRank.begin(), byRank.end(),
                   [&]( int a, int b )
                   {
                       return Rank( a ) < Rank( b );
                   } );

        for( int net : byRank )
        {
            int at = 0;

            for( int i = 0; i < (int) cur.size(); i++ )
            {
                int m = cur[i];

                if( ( settled.count( m ) || inG.count( m ) ) && Rank( m ) < Rank( net ) )
                    at = i + 1;
            }

            cur.insert( cur.begin() + at, net );
        }

        settled.insert( g.begin(), g.end() );
        m_orders.push_back( std::move( cur ) );
    }
}


int BRAID_PLAN::Rank( int aNet ) const
{
    auto it = m_rank.find( aNet );
    return it == m_rank.end() ? -1 : it->second;
}


int BRAID_PLAN::startLane( int aNet ) const
{
    auto it = m_startLane.find( aNet );
    return it == m_startLane.end() ? -1 : it->second;
}


const std::vector<int>& BRAID_PLAN::StageNets( int aStage ) const
{
    static const std::vector<int> empty;

    if( aStage < 0 || aStage >= StageCount() )
        return empty;

    return m_groups[m_stageOrder[aStage]];
}


int BRAID_PLAN::LaneAt( int aNet, int aStage ) const
{
    if( aStage < 0 || aStage >= (int) m_orders.size() )
        return -1;

    const std::vector<int>& order = m_orders[aStage];
    auto                    it = std::find( order.begin(), order.end(), aNet );

    return it == order.end() ? -1 : (int) ( it - order.begin() );
}


bool BRAID_PLAN::Dives( int aNet ) const
{
    for( const std::vector<int>& g : m_groups )
    {
        if( std::find( g.begin(), g.end(), aNet ) != g.end() )
            return true;
    }

    return false;
}


int BRAID_PLAN::ViaCount( const std::set<int>& aLandsOnEitherLayer ) const
{
    int vias = 0;

    for( int k = 0; k < StageCount(); k++ )
    {
        bool last = k == StageCount() - 1;

        for( int net : StageNets( k ) )
            vias += ( last && aLandsOnEitherLayer.count( net ) ) ? 1 : 2;
    }

    return vias;
}


int BRAID_PLAN::InversionCount() const
{
    int count = 0;

    for( int i = 0; i < (int) m_start.size(); i++ )
    {
        for( int j = i + 1; j < (int) m_start.size(); j++ )
        {
            if( Rank( m_start[i] ) > Rank( m_start[j] ) )
                count++;
        }
    }

    return count;
}


bool BRAID_PLAN::inOrder( const std::vector<int>& aNets ) const
{
    std::vector<int> lanes;

    for( int net : aNets )
        lanes.push_back( startLane( net ) );

    std::sort( lanes.begin(), lanes.end() );

    for( int i = 1; i < (int) lanes.size(); i++ )
    {
        if( Rank( m_start[lanes[i - 1]] ) > Rank( m_start[lanes[i]] ) )
            return false;
    }

    return true;
}


std::vector<std::vector<int>> BRAID_PLAN::autoGroups() const
{
    std::vector<int> r;

    for( int net : m_start )
        r.push_back( Rank( net ) );

    std::set<int> keep;

    for( int i : LisIndices( r ) )
        keep.insert( m_start[i] );

    // First fit: each net joins the first group it can follow in order, else starts one.
    std::vector<std::vector<int>> groups;

    for( int net : m_start )
    {
        if( keep.count( net ) )
            continue;

        auto g = std::find_if( groups.begin(), groups.end(),
                               [&]( const std::vector<int>& aGroup )
                               {
                                   return Rank( aGroup.back() ) < Rank( net );
                               } );

        if( g != groups.end() )
            g->push_back( net );
        else
            groups.push_back( { net } );
    }

    return groups;
}


bool BRAID_PLAN::ValidGroups( const std::vector<std::vector<int>>& aGroups,
                              const std::vector<int>& aStartOrder,
                              const std::vector<int>& aTargetOrder )
{
    BRAID_PLAN probe( aStartOrder, aTargetOrder, {} );

    if( !probe.IsValid() )
        return false;

    std::set<int> seen;

    for( const std::vector<int>& g : aGroups )
    {
        if( g.empty() )
            return false;

        for( int net : g )
        {
            // The prototype does not check this; a stranger in a group would garble its plan.
            if( probe.startLane( net ) < 0 )
                return false;
        }

        if( !probe.inOrder( g ) )
            return false;

        for( int net : g )
        {
            if( !seen.insert( net ).second )
                return false;
        }
    }

    std::vector<int> rest;

    for( int net : aStartOrder )
    {
        if( !seen.count( net ) )
            rest.push_back( net );
    }

    return probe.inOrder( rest );
}


const char* BRAID_PLAN::RegroupName( REGROUP_KIND aKind )
{
    switch( aKind )
    {
    case REGROUP_KIND::CURRENT: return "current";
    case REGROUP_KIND::SURFACE: return "surface";
    case REGROUP_KIND::ALONE:   return "alone";
    case REGROUP_KIND::JOIN:    return "join";
    }

    return "?";
}


std::vector<BRAID_PLAN::REGROUP> BRAID_PLAN::Regroupings( int aNet,
                                                          const std::set<int>& aLands ) const
{
    std::vector<REGROUP> out;

    if( !m_valid || startLane( aNet ) < 0 )
        return out;

    // Each group in start-lane order, the groups by their first lane: one spelling per partition
    auto canonical =
            [&]( std::vector<std::vector<int>> aGroups )
            {
                std::vector<std::vector<int>> keyed;

                for( std::vector<int>& g : aGroups )
                {
                    if( g.empty() )
                        continue;

                    std::sort( g.begin(), g.end(),
                               [&]( int a, int b )
                               {
                                   return startLane( a ) < startLane( b );
                               } );

                    keyed.push_back( std::move( g ) );
                }

                std::sort( keyed.begin(), keyed.end(),
                           [&]( const std::vector<int>& a, const std::vector<int>& b )
                           {
                               return startLane( a.front() ) < startLane( b.front() );
                           } );

                return keyed;
            };

    std::set<std::vector<std::vector<int>>> seen;

    auto consider =
            [&]( REGROUP_KIND aKind, int aGroup, const std::vector<std::vector<int>>& aGroups )
            {
                // Group order is kept (it is the stage order with equal dues); only empty
                // groups go
                std::vector<std::vector<int>> groups;

                for( const std::vector<int>& g : aGroups )
                {
                    if( !g.empty() )
                        groups.push_back( g );
                }

                if( !seen.insert( canonical( groups ) ).second )
                    return;

                if( aKind != REGROUP_KIND::CURRENT && !ValidGroups( groups, m_start, m_target ) )
                    return;

                BRAID_PLAN plan( m_start, m_target, m_due, groups );

                REGROUP r;
                r.m_kind = aKind;
                r.m_group = aGroup;
                r.m_groups = plan.Groups();
                r.m_viaCount = plan.ViaCount( aLands );
                r.m_stageCount = plan.StageCount();
                out.push_back( std::move( r ) );
            };

    consider( REGROUP_KIND::CURRENT, -1, m_groups );

    std::vector<std::vector<int>> without = m_groups;

    for( std::vector<int>& g : without )
        g.erase( std::remove( g.begin(), g.end(), aNet ), g.end() );

    if( Dives( aNet ) )
        consider( REGROUP_KIND::SURFACE, -1, without );

    std::vector<std::vector<int>> alone = without;
    alone.push_back( { aNet } );
    consider( REGROUP_KIND::ALONE, -1, alone );

    for( int k = 0; k < (int) without.size(); k++ )
    {
        // Joining the group it is in already is the current plan
        if( std::find( m_groups[k].begin(), m_groups[k].end(), aNet ) != m_groups[k].end() )
            continue;

        std::vector<std::vector<int>> joined = without;
        joined[k].push_back( aNet );
        consider( REGROUP_KIND::JOIN, k, joined );
    }

    return out;
}


BRAID_PLAN::STAGE_LAYOUT BRAID_PLAN::STAGE_LAYOUT::ForPitch( double aPitch )
{
    STAGE_LAYOUT l;
    double       k = aPitch / 11.0;

    l.m_start *= k;
    l.m_endReserve *= k;
    l.m_gap *= k;
    l.m_minLength *= k;
    l.m_perShift *= k;
    l.m_base *= k;
    l.m_minSqueezed *= k;
    return l;
}


std::vector<BRAID_PLAN::STAGE_WINDOW>
BRAID_PLAN::LayoutStages( double aLength, const STAGE_LAYOUT& aLayout,
                          const std::vector<double>& aNudges ) const
{
    std::vector<STAGE_WINDOW> out;
    std::vector<double>       lengths;

    for( int k = 0; k < StageCount(); k++ )
    {
        int shift = 0;

        for( int net : m_start )
            shift = std::max( shift, std::abs( LaneAt( net, k + 1 ) - LaneAt( net, k ) ) );

        lengths.push_back( std::max( aLayout.m_minLength,
                                     aLayout.m_perShift * shift + aLayout.m_base ) );
    }

    if( lengths.empty() )
        return out;

    // Fit every stage into the bundle; squeeze them if they don't.
    double room = aLength - aLayout.m_endReserve - aLayout.m_start
                  - aLayout.m_gap * std::max( 0, StageCount() - 1 );
    double total = 0.0;
    double longest = 0.0;

    for( double l : lengths )
    {
        total += l;
        longest = std::max( longest, l );
    }

    double squeeze = total > room ? std::max( aLayout.m_minSqueezed / longest, room / total )
                                  : 1.0;
    double cursor = aLayout.m_start;

    for( int k = 0; k < StageCount(); k++ )
    {
        double nudge = k < (int) aNudges.size() ? aNudges[k] : 0.0;
        double length = lengths[k] * squeeze;
        double s0 = std::max( cursor, cursor + nudge );

        out.push_back( { s0, s0 + length } );
        cursor = s0 + length + aLayout.m_gap;
    }

    return out;
}


std::vector<BRAID_PLAN::STAGE_WINDOW> BRAID_PLAN::LayoutStages( double aLength ) const
{
    return LayoutStages( aLength, STAGE_LAYOUT() );
}


bool BRAID_PLAN::Schedule( const BRAID_EXITS& aExits, const std::vector<STAGE_WINDOW>& aWindows )
{
    m_scheduled = false;
    m_windows.clear();
    m_need.clear();
    m_exits.clear();
    m_problems.clear();
    m_stretches.clear();

    if( !m_valid || !aExits.IsValid() || (int) aWindows.size() != StageCount() )
        return false;

    std::vector<int> theirs = aExits.StartOrder();
    std::vector<int> ours = m_start;
    std::sort( theirs.begin(), theirs.end() );
    std::sort( ours.begin(), ours.end() );

    if( theirs != ours )
        return false;

    const BRAID_EXITS::PARAMS& params = aExits.Params();

    m_length = aExits.Length();
    m_windows = aWindows;

    // A net can only peel off once no stage moves it any more.
    for( int net : m_start )
        m_need[net] = 0.0;

    for( int k = 0; k < StageCount(); k++ )
    {
        const std::vector<int>& g = StageNets( k );

        for( int net : m_start )
        {
            bool moves = std::find( g.begin(), g.end(), net ) != g.end()
                         || LaneAt( net, k ) != LaneAt( net, k + 1 );

            if( moves )
                m_need[net] = std::max( m_need[net], aWindows[k].m_s1 + params.m_exitMargin );
        }
    }

    m_exits = aExits.Place( m_need );

    for( const BRAID_EXITS::EXIT& e : m_exits )
    {
        double need = Need( e.m_net );

        if( e.m_side != BRAID_EXITS::SIDE::END && need > e.m_s + 1e-6 )
        {
            BRAID_EXITS::PROBLEM p;
            p.m_kind = BRAID_EXITS::PROBLEM_KIND::LATE;
            p.m_net = e.m_net;
            p.m_s = e.m_s;
            p.m_by = need - e.m_s;
            m_problems.push_back( std::move( p ) );
        }
    }

    if( !aWindows.empty() && aWindows.back().m_s1 > m_length - params.m_exitMargin )
    {
        BRAID_EXITS::PROBLEM p;
        p.m_kind = BRAID_EXITS::PROBLEM_KIND::PAST_END;
        p.m_stage = StageCount() - 1;
        p.m_s = aWindows.back().m_s1;
        p.m_by = aWindows.back().m_s1 - ( m_length - params.m_exitMargin );
        m_problems.push_back( std::move( p ) );
    }

    for( BRAID_EXITS::PROBLEM& p : BRAID_EXITS::CheckCrowded( m_exits, params.m_peelLength ) )
        m_problems.push_back( std::move( p ) );

    m_stretches = BRAID_EXITS::BuildStretches( m_length, m_orders, m_windows, m_exits );

    for( BRAID_EXITS::PROBLEM& p : BRAID_EXITS::CheckOutside( m_stretches, m_exits ) )
        m_problems.push_back( std::move( p ) );

    m_scheduled = true;
    return true;
}


double BRAID_PLAN::Need( int aNet ) const
{
    auto it = m_need.find( aNet );
    return it == m_need.end() ? 0.0 : it->second;
}


const BRAID_EXITS::EXIT* BRAID_PLAN::ExitOf( int aNet ) const
{
    for( const BRAID_EXITS::EXIT& e : m_exits )
    {
        if( e.m_net == aNet )
            return &e;
    }

    return nullptr;
}


int BRAID_PLAN::LateCount() const
{
    int late = 0;

    for( const BRAID_EXITS::PROBLEM& p : m_problems )
    {
        if( p.m_kind == BRAID_EXITS::PROBLEM_KIND::LATE
            || p.m_kind == BRAID_EXITS::PROBLEM_KIND::PAST_END )
        {
            late++;
        }
    }

    return late;
}


const BRAID_EXITS::STRETCH* BRAID_PLAN::StretchAt( double aS ) const
{
    return BRAID_EXITS::StretchAt( m_stretches, aS );
}


std::vector<int> BRAID_PLAN::NetsAt( double aS ) const
{
    const BRAID_EXITS::STRETCH* st = StretchAt( aS );
    return st ? st->m_from : std::vector<int>();
}


int BRAID_PLAN::LaneAtArc( int aNet, double aS ) const
{
    std::vector<int> nets = NetsAt( aS );
    auto             it = std::find( nets.begin(), nets.end(), aNet );

    return it == nets.end() ? -1 : (int) ( it - nets.begin() );
}


std::vector<int> BRAID_PLAN::LisIndices( const std::vector<int>& aSeq )
{
    int              n = (int) aSeq.size();
    std::vector<int> len( n, 1 );
    std::vector<int> prev( n, -1 );

    for( int i = 0; i < n; i++ )
    {
        for( int j = 0; j < i; j++ )
        {
            if( aSeq[j] < aSeq[i] && len[j] + 1 > len[i] )
            {
                len[i] = len[j] + 1;
                prev[i] = j;
            }
        }
    }

    std::vector<int> out;

    if( n == 0 )
        return out;

    int best = 0;

    for( int i = 1; i < n; i++ )
    {
        if( len[i] > len[best] )
            best = i;
    }

    for( int i = best; i >= 0; i = prev[i] )
        out.push_back( i );

    std::reverse( out.begin(), out.end() );
    return out;
}

} // namespace PNS
