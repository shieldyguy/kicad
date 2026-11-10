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

#include "pns_braid_river.h"
#include "pns_braid_arcs.h"

#include <math/util.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <sstream>
#include <unordered_map>

namespace PNS {

namespace
{

constexpr double EPS = 1e-9;

/// How far out of a pad its approach is taken (IU), for where its event stands.
constexpr double APPROACH = 2e6;

/// Lanes this much (IU) further apart than the clearance asks.
constexpr int LANE_MARGIN = 30000;

/// The lanes' offsets are tabulated this often along the spine (IU).
constexpr double TABLE_STEP = 100000.0;

/// Indices into aSeq of a longest strictly increasing subsequence (patience, earliest ties).
std::vector<int> lis( const std::vector<int>& aSeq )
{
    const int        n = (int) aSeq.size();
    std::vector<int> tails;      // index of the smallest tail of each length
    std::vector<int> prev( n, -1 );

    for( int i = 0; i < n; i++ )
    {
        int lo = 0;
        int hi = (int) tails.size();

        while( lo < hi )
        {
            const int mid = ( lo + hi ) / 2;

            if( aSeq[tails[mid]] < aSeq[i] )
                lo = mid + 1;
            else
                hi = mid;
        }

        if( lo > 0 )
            prev[i] = tails[lo - 1];

        if( lo == (int) tails.size() )
            tails.push_back( i );
        else
            tails[lo] = i;
    }

    std::vector<int> out;

    for( int k = tails.empty() ? -1 : tails.back(); k >= 0; k = prev[k] )
        out.push_back( k );

    std::reverse( out.begin(), out.end() );
    return out;
}


/// Most closed intervals overlapping at once.
int density( const std::vector<std::pair<double, double>>& aIntervals )
{
    std::vector<std::pair<double, int>> ev;

    for( const auto& [a, b] : aIntervals )
    {
        ev.emplace_back( a, 0 );   // opens sort before closes at a tie: closed intervals
        ev.emplace_back( b, 1 );
    }

    std::sort( ev.begin(), ev.end() );

    int cur = 0;
    int best = 0;

    for( const auto& [s, kind] : ev )
    {
        cur += kind == 0 ? 1 : -1;
        best = std::max( best, cur );
    }

    return best;
}


/**
 * The river's own copper, for checking a piece against the other nets' pieces: tracks as
 * segments with their half width, vias as points with their radius, in a grid of cells.
 */
class RIVER_COPPER
{
public:
    struct ITEM
    {
        int m_net;
        int m_layer;     ///< 0 front, 1 back, -1 a through via.
        SEG m_seg;
        int m_r;         ///< Half the width, a via's radius.
    };

    RIVER_COPPER( int aClearance, int aHoleR, int aHoleToHole ) :
            m_clr( aClearance ),
            m_holeR( aHoleR ),
            m_h2h( aHoleToHole )
    {
    }

    /// The net of the first item of another net aItem comes too near, -1 when none.
    int Clash( const ITEM& aItem, std::string* aHow = nullptr ) const
    {
        const int grow = aItem.m_r + m_maxR + std::max( m_clr, m_h2h + 2 * m_holeR );
        int       found = -1;

        cells( aItem.m_seg, grow,
               [&]( long long aKey )
               {
                   if( found >= 0 )
                       return;

                   auto it = m_grid.find( aKey );

                   if( it == m_grid.end() )
                       return;

                   for( int idx : it->second )
                   {
                       const ITEM& o = m_items[idx];

                       if( !m_alive[idx] || o.m_net == aItem.m_net )
                           continue;

                       const bool aVia = aItem.m_layer < 0;
                       const bool oVia = o.m_layer < 0;

                       if( !aVia && !oVia && aItem.m_layer != o.m_layer )
                           continue;

                       double need = aItem.m_r + o.m_r + m_clr;

                       if( aVia && oVia )
                           need = std::max( need, 2.0 * m_holeR + m_h2h );

                       const int dist = aItem.m_seg.Distance( o.m_seg );

                       if( dist < need )
                       {
                           found = o.m_net;

                           if( aHow )
                           {
                               std::ostringstream w;
                               w.precision( 3 );
                               w << ( oVia ? "via" : o.m_layer ? "back track" : "front track" )
                                 << " at (" << o.m_seg.A.x / 1e6 << ", " << o.m_seg.A.y / 1e6
                                 << "), " << ( dist - aItem.m_r - o.m_r ) / 1e6 << " mm apart";
                               *aHow = w.str();
                           }

                           return;
                       }
                   }
               } );

        return found;
    }

    void Add( const ITEM& aItem )
    {
        const int idx = (int) m_items.size();
        m_items.push_back( aItem );
        m_alive.push_back( true );
        m_maxR = std::max( m_maxR, aItem.m_r );
        cells( aItem.m_seg, aItem.m_r, [&]( long long aKey ) { m_grid[aKey].push_back( idx ); } );
    }

    void Remove( int aNet )
    {
        for( size_t i = 0; i < m_items.size(); i++ )
        {
            if( m_items[i].m_net == aNet )
                m_alive[i] = false;
        }
    }

private:
    static constexpr int CELL = 1000000;

    template <typename F>
    void cells( const SEG& aSeg, int aGrow, F aVisit ) const
    {
        const int x0 = (int) std::floor( ( std::min( aSeg.A.x, aSeg.B.x ) - aGrow ) / (double) CELL );
        const int x1 = (int) std::floor( ( std::max( aSeg.A.x, aSeg.B.x ) + aGrow ) / (double) CELL );
        const int y0 = (int) std::floor( ( std::min( aSeg.A.y, aSeg.B.y ) - aGrow ) / (double) CELL );
        const int y1 = (int) std::floor( ( std::max( aSeg.A.y, aSeg.B.y ) + aGrow ) / (double) CELL );

        for( int x = x0; x <= x1; x++ )
        {
            for( int y = y0; y <= y1; y++ )
                aVisit( ( (long long) x << 32 ) ^ (long long) (unsigned) y );
        }
    }

    int                                             m_clr;
    int                                             m_holeR;
    int                                             m_h2h;
    int                                             m_maxR = 0;
    std::vector<ITEM>                               m_items;
    std::vector<bool>                               m_alive;
    std::unordered_map<long long, std::vector<int>> m_grid;
};

} // namespace


const char* BRAID_RIVER::SideName( SIDE aSide )
{
    switch( aSide )
    {
    case SIDE::START: return "start";
    case SIDE::LEFT:  return "left";
    case SIDE::RIGHT: return "right";
    case SIDE::END:   return "end";
    }

    return "?";
}


const char* BRAID_RIVER::KindName( EVENT_KIND aKind )
{
    switch( aKind )
    {
    case EVENT_KIND::JOIN:  return "join";
    case EVENT_KIND::TAP:   return "tap";
    case EVENT_KIND::LEAVE: return "leave";
    }

    return "?";
}


BRAID_RIVER::BRAID_RIVER( const std::vector<NET>& aNets, double aLength, const PARAMS& aParams ) :
        m_length( aLength ),
        m_params( aParams )
{
    if( aLength <= 0.0 )
        return;

    // Contacts in order: START first (across), beside by s, END last (across)
    auto order =
            []( const CONTACT& a, const CONTACT& b )
            {
                auto rank = []( SIDE s ) { return s == SIDE::START ? 0 : s == SIDE::END ? 2 : 1; };

                if( rank( a.m_side ) != rank( b.m_side ) )
                    return rank( a.m_side ) < rank( b.m_side );

                if( rank( a.m_side ) != 1 )
                    return a.m_across < b.m_across;

                return a.m_s < b.m_s;
            };

    for( const NET& net : aNets )
    {
        if( net.m_contacts.size() < 2 )
        {
            m_dropped.push_back( net.m_net );
            continue;
        }

        ITEM item;
        item.m_net = net.m_net;
        item.m_contacts = net.m_contacts;
        std::stable_sort( item.m_contacts.begin(), item.m_contacts.end(), order );

        // Two START (END) contacts: the river cannot tap its own ends; keep the first
        auto dupe = [&]( SIDE aSide, bool aFirst )
        {
            int count = 0;

            for( const CONTACT& c : item.m_contacts )
                count += c.m_side == aSide;

            while( count-- > 1 )
            {
                if( aFirst )
                    item.m_contacts.erase( item.m_contacts.begin() + 1 );
                else
                    item.m_contacts.erase( item.m_contacts.end() - 2 );
            }
        };

        dupe( SIDE::START, true );
        dupe( SIDE::END, false );

        if( item.m_contacts.size() < 2 )
        {
            m_dropped.push_back( net.m_net );
            continue;
        }

        const CONTACT& first = item.m_contacts.front();
        const CONTACT& last = item.m_contacts.back();

        item.m_s0 = first.m_side == SIDE::START ? 0.0 : first.m_s;
        item.m_s1 = last.m_side == SIDE::END ? m_length : last.m_s;

        if( item.m_s1 < item.m_s0 )
            std::swap( item.m_s0, item.m_s1 );

        double pull = 0.0;
        int    count = 0;

        for( const CONTACT& c : item.m_contacts )
        {
            if( c.m_side == SIDE::LEFT )
                pull -= 1.0;
            else if( c.m_side == SIDE::RIGHT )
                pull += 1.0;
            else
                continue;

            count++;
        }

        item.m_pull = count ? pull / count : 0.0;
        m_items.push_back( item );
    }

    if( m_items.empty() )
        return;

    m_valid = true;

    std::vector<std::pair<double, double>> raw, gapped;

    for( const ITEM& it : m_items )
    {
        raw.emplace_back( it.m_s0, it.m_s1 );
        gapped.emplace_back( it.m_s0, it.m_s1 + m_params.m_reuseGap );
    }

    m_density = density( raw );
    m_gappedDensity = density( gapped );
    // Two starts: the START nets in their order across the start, and free.  The better wins.
    // With lanes the board blocks, each width from the least to m_maxExtraLanes more is tried
    // (a wider river stands its lanes elsewhere), the one leaving fewest nets without a lane,
    // then fewest vias, wins
    const int        least = m_gappedDensity + std::max( 0, m_params.m_extraLanes );
    const int        most = m_params.m_laneBlocked ? least + std::max( 0, m_params.m_maxExtraLanes )
                                                   : least;
    std::vector<int> lane;
    int              best = 0;
    int              bestWidth = least;

    for( int w = least; w <= most; w++ )
    {
        m_width = w;

        std::vector<int> cand = solve( true );
        int              c = cost( cand, false );
        int              greedy = m_lastGreedy;

        if( m_params.m_freeStartOrder )
        {
            std::vector<int> other = solve( false );
            const int        c2 = cost( other, false );

            if( c2 < c )
            {
                cand = other;
                c = c2;
                greedy = m_lastGreedy;
            }
        }

        if( lane.empty() || c < best )
        {
            lane = cand;
            best = c;
            bestWidth = m_width;
            m_greedyCost = greedy;
        }

        // Every net has a lane: wider only costs room
        if( std::count( lane.begin(), lane.end(), -1 ) == 0 && !lane.empty() && w >= least
            && c < m_params.m_unplacedCost )
        {
            break;
        }
    }

    m_width = bestWidth;

    // ---- The result
    cost( lane, true );

    for( size_t i = 0; i < m_items.size(); i++ )
    {
        RUN run;
        run.m_net = m_items[i].m_net;
        run.m_lane = lane[i];
        run.m_s0 = m_items[i].m_s0;
        run.m_s1 = m_items[i].m_s1;
        run.m_events = m_itemEvents[(int) i];
        m_runs.push_back( run );
    }

    std::vector<double> cuts = { 0.0, m_length };

    for( const ITEM& it : m_items )
    {
        cuts.push_back( it.m_s0 );
        cuts.push_back( it.m_s1 );
    }

    std::sort( cuts.begin(), cuts.end() );
    cuts.erase( std::unique( cuts.begin(), cuts.end(),
                             []( double a, double b ) { return std::abs( a - b ) < EPS; } ),
                cuts.end() );

    for( size_t k = 0; k + 1 < cuts.size(); k++ )
    {
        SECTION sec;
        sec.m_s0 = cuts[k];
        sec.m_s1 = cuts[k + 1];
        const double mid = ( sec.m_s0 + sec.m_s1 ) / 2.0;

        for( size_t i = 0; i < m_items.size(); i++ )
        {
            if( lane[i] >= 0 && m_items[i].m_s0 <= mid && mid <= m_items[i].m_s1 )
            {
                sec.m_count++;
                sec.m_lo = sec.m_lo < 0 ? lane[i] : std::min( sec.m_lo, lane[i] );
                sec.m_hi = std::max( sec.m_hi, lane[i] );
            }
        }

        m_sections.push_back( sec );
    }
}


std::vector<int> BRAID_RIVER::solve( bool aMonotoneStart )
{
    // ---- Greedy, in order of s0, START nets across the start
    std::vector<int> byStart( m_items.size() );
    std::iota( byStart.begin(), byStart.end(), 0 );

    auto isStart = [&]( int i ) { return m_items[i].m_contacts.front().m_side == SIDE::START; };

    std::stable_sort( byStart.begin(), byStart.end(),
                      [&]( int a, int b )
                      {
                          const ITEM& A = m_items[a];
                          const ITEM& B = m_items[b];

                          if( isStart( a ) != isStart( b ) )
                              return isStart( a );

                          if( isStart( a ) )
                              return A.m_contacts.front().m_across < B.m_contacts.front().m_across;

                          return A.m_s0 < B.m_s0;
                      } );

    int startsLeft = 0;

    for( size_t i = 0; i < m_items.size(); i++ )
        startsLeft += isStart( (int) i );

    // Where each net would like to ride: its sides' pull, from lane 0 (LEFT) to W - 1 (RIGHT).
    // START nets with no pull (through to the end) spread about the middle in their order
    // across, so they do not crowd the middle lane and push the side nets inward
    std::map<int, double> neutralRank;
    int                   neutral = 0;

    for( int i : byStart )
    {
        if( isStart( i ) && std::abs( m_items[i].m_pull ) < 0.5 )
            neutralRank[i] = neutral++;
    }

    auto preference = [&]( int i )
    {
        double pref = ( m_items[i].m_pull + 1.0 ) / 2.0 * ( m_width - 1 );

        if( neutralRank.count( i ) )
            pref = ( m_width - 1 ) / 2.0 + neutralRank[i] - ( neutral - 1 ) / 2.0;

        return pref;
    };

    std::vector<int> lane( m_items.size(), -1 );
    int              lastStart = -1;

    for( int i : byStart )
    {
        const double pref = preference( i );
        int          best = -1;
        int          bestCost = 0;
        double       bestPref = 0.0;
        const bool   start = isStart( i );

        for( int l = 0; l < m_width; l++ )
        {
            if( !fits( lane, i, l ) )
                continue;

            // In order across the start: above the last START lane, room left for the rest
            if( start && aMonotoneStart && ( l <= lastStart || l > m_width - startsLeft ) )
                continue;

            lane[i] = l;
            const int    c = cost( lane, false );
            const double p = std::abs( l - pref );
            lane[i] = -1;

            if( best < 0 || c < bestCost || ( c == bestCost && p < bestPref - EPS ) )
            {
                best = l;
                bestCost = c;
                bestPref = p;
            }
        }

        // The left-edge colouring always finds one (START nets all overlap at 0, so they fit
        // in order); a safety net all the same.  With lanes the board blocks there may be
        // none: the net stays without a lane (unplaced, costly)
        if( best < 0 )
        {
            for( int l = 0; l < m_width && best < 0; l++ )
            {
                if( fits( lane, i, l ) )
                    best = l;
            }

            if( best < 0 && !m_params.m_laneBlocked )
                best = m_width++;
        }

        lane[i] = best;

        if( start && best >= 0 )
        {
            lastStart = best;
            startsLeft--;
        }
    }

    m_lastGreedy = cost( lane, false );

    // ---- Improve: moves, swaps of two nets, swaps of two whole lanes, while the vias drop
    int current = m_lastGreedy;

    for( int round = 0; round < m_params.m_improveRounds; round++ )
    {
        bool improved = false;

        for( size_t i = 0; i < m_items.size(); i++ )
        {
            for( int l = 0; l < m_width; l++ )
            {
                if( l == lane[i] || !fits( lane, (int) i, l, (int) i ) )
                    continue;

                const int keep = lane[i];
                lane[i] = l;
                const int c = cost( lane, false );

                if( c < current )
                {
                    current = c;
                    improved = true;
                }
                else
                {
                    lane[i] = keep;
                }
            }
        }

        for( size_t i = 0; i < m_items.size(); i++ )
        {
            for( size_t j = i + 1; j < m_items.size(); j++ )
            {
                const int li = lane[i];
                const int lj = lane[j];

                if( li == lj || li < 0 || lj < 0 )
                    continue;

                lane[i] = -1;
                lane[j] = -1;

                const bool ok = fits( lane, (int) i, lj ) && fits( lane, (int) j, li );

                if( ok )
                {
                    lane[i] = lj;
                    lane[j] = li;
                    const int c = cost( lane, false );

                    if( c < current )
                    {
                        current = c;
                        improved = true;
                        continue;
                    }
                }

                lane[i] = li;
                lane[j] = lj;
            }
        }

        for( int a = 0; a < m_width; a++ )
        {
            for( int b = a + 1; b < m_width; b++ )
            {
                std::vector<int> swapped = lane;

                for( int& l : swapped )
                    l = l == a ? b : l == b ? a : l;

                const int c = cost( swapped, false );

                if( c < current )
                {
                    lane = swapped;
                    current = c;
                    improved = true;
                }
            }
        }

        if( !improved )
            break;
    }

    return lane;
}


bool BRAID_RIVER::fits( const std::vector<int>& aLane, int aItem, int aLaneNo, int aIgnore ) const
{
    const ITEM&  me = m_items[aItem];
    const double gap = m_params.m_reuseGap;

    for( size_t j = 0; j < m_items.size(); j++ )
    {
        if( (int) j == aItem || (int) j == aIgnore || aLane[j] != aLaneNo )
            continue;

        const ITEM& o = m_items[j];

        if( me.m_s0 <= o.m_s1 + gap && o.m_s0 <= me.m_s1 + gap )
            return false;
    }

    if( m_params.m_laneBlocked
        && m_params.m_laneBlocked( 2 * aLaneNo - ( m_width - 1 ), me.m_s0, me.m_s1 ) )
    {
        return false;
    }

    return true;
}


int BRAID_RIVER::fanCost( const std::vector<int>& aLane, bool aEnd, bool aDetail )
{
    const SIDE side = aEnd ? SIDE::END : SIDE::START;

    // (across, item, contact index)
    std::vector<std::tuple<double, int, int>> fan;

    for( size_t i = 0; i < m_items.size(); i++ )
    {
        if( aLane[i] < 0 )
            continue;

        const std::vector<CONTACT>& cs = m_items[i].m_contacts;
        const int                   k = aEnd ? (int) cs.size() - 1 : 0;

        if( cs[k].m_side == side )
            fan.emplace_back( cs[k].m_across, (int) i, k );
    }

    std::sort( fan.begin(), fan.end() );

    std::vector<int> seq;

    for( const auto& f : fan )
        seq.push_back( aLane[std::get<1>( f )] );

    std::vector<bool> front( fan.size(), false );

    for( int k : lis( seq ) )
        front[k] = true;

    std::vector<int> restIdx, rest;

    for( size_t k = 0; k < fan.size(); k++ )
    {
        if( !front[k] )
        {
            restIdx.push_back( (int) k );
            rest.push_back( seq[k] );
        }
    }

    std::vector<bool> back( fan.size(), false );

    for( int k : lis( rest ) )
        back[restIdx[k]] = true;

    int total = 0;

    if( aDetail )
        ( aEnd ? m_backEnd : m_backStart ).clear();

    for( size_t k = 0; k < fan.size(); k++ )
    {
        const auto& [across, item, ci] = fan[k];
        const CONTACT& c = m_items[item].m_contacts[ci];
        int            vias = 0;
        bool           unresolved = false;

        if( !front[k] )
        {
            if( back[k] && m_params.m_freeStartOrder )
            {
                vias = c.m_eitherLayer ? 1 : 2;
                total += vias;
            }
            else
            {
                unresolved = true;
                total += m_params.m_unresolvedCost;
            }
        }

        if( aDetail )
        {
            EVENT ev;
            ev.m_net = m_items[item].m_net;
            ev.m_kind = aEnd ? EVENT_KIND::LEAVE : EVENT_KIND::JOIN;
            ev.m_side = side;
            ev.m_s = aEnd ? m_length : 0.0;
            ev.m_contact = c.m_id;
            ev.m_dives = !front[k] && !unresolved;
            ev.m_unresolved = unresolved;
            ev.m_vias = vias;

            if( ev.m_dives )
                ( aEnd ? m_backEnd : m_backStart ).insert( ev.m_net );

            m_itemEvents[item].push_back( (int) m_events.size() );
            m_events.push_back( ev );
        }
    }

    return total;
}


int BRAID_RIVER::cost( const std::vector<int>& aLane, bool aDetail )
{
    if( aDetail )
    {
        m_events.clear();
        m_itemEvents.clear();
    }

    int total = fanCost( aLane, false, aDetail );

    for( size_t i = 0; i < m_items.size(); i++ )
    {
        if( aLane[i] < 0 )
        {
            total += m_params.m_unplacedCost;
            continue;
        }

        const ITEM& it = m_items[i];
        const int   n = (int) it.m_contacts.size();

        for( int k = 0; k < n; k++ )
        {
            const CONTACT& c = it.m_contacts[k];

            if( c.m_side == SIDE::START || c.m_side == SIDE::END )
                continue;

            const bool       left = c.m_side == SIDE::LEFT;
            std::vector<int> crossed;
            bool             blocked = false;

            for( size_t j = 0; j < m_items.size(); j++ )
            {
                if( j == i || aLane[j] < 0 )
                    continue;

                const ITEM& o = m_items[j];

                if( o.m_s0 - EPS > c.m_s || c.m_s > o.m_s1 + EPS )
                    continue;

                if( left ? aLane[j] < aLane[i] : aLane[j] > aLane[i] )
                {
                    blocked = true;

                    if( !aDetail )
                        break;

                    crossed.push_back( o.m_net );
                }
            }

            const int vias = blocked ? ( c.m_eitherLayer ? 1 : 2 ) : 0;
            total += vias;

            if( aDetail )
            {
                EVENT ev;
                ev.m_net = it.m_net;
                ev.m_kind = k == 0 ? EVENT_KIND::JOIN
                                   : k == n - 1 ? EVENT_KIND::LEAVE : EVENT_KIND::TAP;
                ev.m_side = c.m_side;
                ev.m_s = c.m_s;
                ev.m_contact = c.m_id;
                ev.m_dives = blocked;
                ev.m_vias = vias;
                ev.m_crossed = crossed;
                m_itemEvents[(int) i].push_back( (int) m_events.size() );
                m_events.push_back( ev );
            }
        }
    }

    total += fanCost( aLane, true, aDetail );

    if( aDetail )
    {
        // Each net's events join first, leave last
        for( auto& [item, evs] : m_itemEvents )
        {
            std::stable_sort( evs.begin(), evs.end(),
                              [&]( int a, int b )
                              {
                                  auto rank = [&]( const EVENT& e )
                                  {
                                      return e.m_kind == EVENT_KIND::JOIN ? 0
                                             : e.m_kind == EVENT_KIND::TAP ? 1 : 2;
                                  };

                                  if( rank( m_events[a] ) != rank( m_events[b] ) )
                                      return rank( m_events[a] ) < rank( m_events[b] );

                                  return m_events[a].m_s < m_events[b].m_s;
                              } );
        }
    }

    return total;
}


const BRAID_RIVER::RUN* BRAID_RIVER::RunOf( int aNet ) const
{
    for( const RUN& r : m_runs )
    {
        if( r.m_net == aNet )
            return &r;
    }

    return nullptr;
}


int BRAID_RIVER::ViaCount() const
{
    int n = 0;

    for( const EVENT& e : m_events )
        n += e.m_vias;

    return n;
}


int BRAID_RIVER::DiveCount() const
{
    int n = 0;

    for( const EVENT& e : m_events )
        n += e.m_dives;

    return n;
}


int BRAID_RIVER::UnresolvedCount() const
{
    int n = 0;

    for( const EVENT& e : m_events )
        n += e.m_unresolved;

    return n;
}


int BRAID_RIVER::UnplacedCount() const
{
    int n = 0;

    for( const RUN& r : m_runs )
        n += r.m_lane < 0;

    return n;
}


std::vector<int> BRAID_RIVER::NetsAt( double aS ) const
{
    std::vector<std::pair<int, int>> here;

    for( const RUN& r : m_runs )
    {
        if( r.m_lane >= 0 && r.m_s0 - EPS <= aS && aS <= r.m_s1 + EPS )
            here.emplace_back( r.m_lane, r.m_net );
    }

    std::sort( here.begin(), here.end() );

    std::vector<int> out;

    for( const auto& [l, n] : here )
        out.push_back( n );

    return out;
}


std::string BRAID_RIVER::Text() const
{
    std::ostringstream o;

    o << m_width << " lanes (density " << m_density << ", " << m_gappedDensity
      << " with the reuse gap), " << ViaCount() << " vias (" << m_greedyCost
      << " greedy), " << DiveCount() << " dives, " << UnresolvedCount() << " unresolved";

    if( UnplacedCount() )
        o << ", " << UnplacedCount() << " without a lane free of the board";
    return o.str();
}


// ============================================================================================
// BRAID_RIVER_BUILD
// ============================================================================================

BRAID_RIVER_BUILD::BRAID_RIVER_BUILD( const std::vector<VECTOR2I>& aSpine,
                                      const std::vector<PAD>& aPads, const PARAMS& aParams ) :
        m_params( aParams )
{
    if( aSpine.size() < 2 )
        return;

    // A hair over the clearance: where bubbles move lanes together their spacing across the
    // slope is a little less than along the normal, and the arcs stand within a few um of
    // their chords
    // Lanes a pitch apart for the widest net in the river (each net drawn at its own width)
    m_widest = m_params.m_trackWidth;

    for( const auto& [net, w] : m_params.m_netWidth )
        m_widest = std::max( m_widest, w );

    m_pitch = m_widest + m_params.m_clearance + LANE_MARGIN;

    const double viaR = m_params.m_viaDiameter / 2.0;
    const double tw2 = m_widest / 2.0;

    // A via in a lane: its neighbours step out until they keep the clearance to it, and two
    // vias side by side keep it to each other
    const double clrM = m_params.m_clearance + m_params.m_margin + 5000.0;   // as checked

    m_bubble = std::max( { 0.0, viaR + clrM + tw2 - m_pitch, ( 2.0 * viaR + clrM - m_pitch ) / 2.0 } );
    m_bubbleFlat = viaR + clrM + tw2;
    m_bubbleRamp = std::max( 16.0 * m_bubble, 4e6 );

    // Neighbouring peels on one side are parallel curves: a little more than a pitch apart
    // along the spine keeps them a pitch apart.  A freed lane waits longer: the peel leaving it
    // and the one coming in must not meet
    if( m_params.m_eventGap <= 0.0 )
        m_params.m_eventGap = 1.5 * m_pitch;

    if( m_params.m_reuseGap <= 0.0 )
        m_params.m_reuseGap = 2.0 * ( m_params.m_viaDiameter + m_params.m_clearance );

    for( int net : m_params.m_exclude )
        m_leftOut[net] = "kept out by the job";

    // The radius depends on the width, the width on the plan, the plan on the rounded spine:
    // round, plan, and round again when the river came out wider than the corners hold.  And
    // round after round, the nets that could not be drawn clean are left out and the river is
    // planned again without them
    int radius = std::max( m_params.m_cornerRadius, 2 * m_pitch );

    // Planning again without the nets left out moves every lane, and some that were clean are
    // not any more: the rounds do not always get better.  The best round is kept (most nets
    // drawn, then fewest vias), made again from what it left out
    std::vector<std::pair<int, int>>        scores;

    auto score =
            [&]() -> std::pair<int, int>
            {
                int drawn = 0;

                for( const NET_RESULT& r : m_nets )
                    drawn += r.m_status == "river" || r.m_status == "crossing";

                return { drawn, -ViaCount() };
            };

    auto planAndRound =
            [&]() -> bool
            {
                for( int pass = 0; pass < 3; pass++ )
                {
                    roundSpine( aSpine, radius );

                    if( m_length <= 0.0 )
                        return false;

                    build( aPads );

                    if( !m_plan || !m_plan->IsValid() )
                        return false;

                    // The widest the lanes stand from the spine anywhere (bubbles and openings
                    // in), and a pitch inside the innermost
                    double half = ( m_plan->Width() - 1 ) / 2.0 * m_pitch + 2.0 * m_bubble;

                    for( const std::vector<double>& row : m_table )
                    {
                        if( !row.empty() )
                            half = std::max( { half, -row.front(), row.back() } );
                    }

                    const int need = (int) std::ceil( half + m_pitch );

                    if( need <= radius )
                        break;

                    radius = std::max( need, m_params.m_cornerRadius );
                }

                return true;
            };

    // Each round tries the event orders (which curves get the room first), the best kept
    struct TRY
    {
        std::map<int, std::string> m_leftOut;
        std::vector<LANE_BLOCK>    m_blocks;
        int                        m_order;
    };

    std::vector<TRY> tries;
    const int        orders = std::max( 1, std::min( 3, m_params.m_orders ) );

    for( m_rounds = 1; m_rounds <= std::max( 1, m_params.m_rounds ); m_rounds++ )
    {
        const std::vector<LANE_BLOCK> blocksBefore = m_laneBlocks;
        std::pair<int, int>           roundBest( -2, 0 );
        std::map<int, std::string>    bestFailed;
        std::set<int>                 bestLaneFailed;
        std::vector<LANE_BLOCK>       bestBlocks;
        bool                          any = false;

        for( int order = 0; order < orders; order++ )
        {
            m_order = order;
            m_laneBlocks = blocksBefore;
            tries.push_back( { m_leftOut, blocksBefore, order } );

            if( !planAndRound() )
            {
                scores.emplace_back( -1, 0 );
                continue;
            }

            any = true;
            scores.push_back( score() );

            if( scores.back() > roundBest )
            {
                roundBest = scores.back();
                bestFailed = m_failed;
                bestLaneFailed = m_laneFailed;
                bestBlocks = m_laneBlocks;
            }
        }

        if( !any )
        {
            if( m_rounds == 1 )
                return;

            break;
        }

        m_failed = bestFailed;
        m_laneFailed = bestLaneFailed;
        m_laneBlocks = bestBlocks;

        if( m_failed.empty() || m_rounds == m_params.m_rounds || m_params.m_drawDirty )
            break;

        // A net whose lane the board blocked is planned again around the block, kept
        for( const auto& [net, why] : m_failed )
        {
            if( !m_laneFailed.count( net ) || !m_params.m_laneProbe || !m_params.m_trackBlocked
                || m_params.m_bank )
            {
                m_leftOut[net] = why;
            }
        }
    }

    m_rounds = std::min( m_rounds, std::max( 1, m_params.m_rounds ) );

    // On a tie the later try: it plans only what it draws, so its river is no wider
    size_t best = 0;

    for( size_t i = 1; i < scores.size(); i++ )
    {
        if( scores[i] >= scores[best] )
            best = i;
    }

    m_bestRound = (int) best / orders + 1;

    if( best + 1 != scores.size() || scores.back().first < 0 )
    {
        m_leftOut = tries[best].m_leftOut;
        m_laneBlocks = tries[best].m_blocks;
        m_order = tries[best].m_order;
        planAndRound();
    }

    m_radius = radius;
    m_valid = true;
}



BRAID_RIVER_BUILD::~BRAID_RIVER_BUILD() = default;


void BRAID_RIVER_BUILD::roundSpine( const std::vector<VECTOR2I>& aSpine, int aRadius )
{
    m_pts.clear();
    m_arc.clear();
    m_tan.clear();
    m_problems.erase( std::remove_if( m_problems.begin(), m_problems.end(),
                                      []( const PROBLEM& p ) { return p.m_kind == "corner"; } ),
                      m_problems.end() );

    std::vector<VECTOR2D> v;

    for( const VECTOR2I& p : aSpine )
    {
        if( v.empty() || ( VECTOR2D( p ) - v.back() ).EuclideanNorm() > 1.0 )
            v.push_back( VECTOR2D( p ) );
    }

    if( v.size() < 2 )
        return;

    // Per corner: tangent points and the arc between
    struct CORNER
    {
        VECTOR2D a, b, c;    // tangent in, tangent out, centre
        double   r;
        bool     arc;
    };

    std::vector<CORNER> corners( v.size() );

    for( size_t i = 1; i + 1 < v.size(); i++ )
    {
        VECTOR2D d0 = v[i] - v[i - 1];
        VECTOR2D d1 = v[i + 1] - v[i];
        const double l0 = d0.EuclideanNorm();
        const double l1 = d1.EuclideanNorm();
        d0 = d0 / l0;
        d1 = d1 / l1;

        const double cosT = std::clamp( d0.Dot( d1 ), -1.0, 1.0 );
        const double theta = std::acos( cosT );

        CORNER& c = corners[i];
        c.arc = theta > 1e-4;

        if( !c.arc )
        {
            c.a = c.b = v[i];
            continue;
        }

        double r = aRadius;
        double t = r * std::tan( theta / 2.0 );

        // Room on each side: half the segment where a corner shares it, all of it at an end
        const double room0 = i == 1 ? l0 : l0 / 2.0;
        const double room1 = i + 2 == v.size() ? l1 : l1 / 2.0;
        const double room = std::min( room0, room1 );

        if( t > room )
        {
            t = room;
            r = t / std::tan( theta / 2.0 );

            PROBLEM p;
            p.m_kind = "corner";
            p.m_at = VECTOR2I( v[i] );
            p.m_words = "corner rounded to " + std::to_string( r / 1e6 ).substr( 0, 5 )
                        + " mm, less than the river needs";
            m_problems.push_back( p );
        }

        c.r = r;
        c.a = v[i] - d0 * t;
        c.b = v[i] + d1 * t;

        // Centre: from a, along the normal toward the turn
        const double   cross = d0.x * d1.y - d0.y * d1.x;
        const VECTOR2D nrm = cross > 0 ? VECTOR2D( -d0.y, d0.x ) : VECTOR2D( d0.y, -d0.x );
        c.c = c.a + nrm * r;
    }

    const double step = std::min( m_params.m_step, 100000.0 );

    auto push =
            [&]( const VECTOR2D& p, const VECTOR2D& t )
            {
                if( !m_pts.empty() )
                {
                    const double d = ( p - m_pts.back() ).EuclideanNorm();

                    if( d < 1.0 )
                        return;

                    m_arc.push_back( m_arc.back() + d );
                }
                else
                {
                    m_arc.push_back( 0.0 );
                }

                m_pts.push_back( p );
                m_tan.push_back( t );
            };

    auto line =
            [&]( const VECTOR2D& a, const VECTOR2D& b )
            {
                const VECTOR2D d = b - a;
                const double   len = d.EuclideanNorm();

                if( len < 1.0 )
                    return;

                const VECTOR2D t = d / len;
                const int      n = std::max( 1, (int) std::ceil( len / step ) );

                for( int k = 0; k <= n; k++ )
                    push( a + d * ( (double) k / n ), t );
            };

    VECTOR2D at = v[0];

    for( size_t i = 1; i < v.size(); i++ )
    {
        if( i + 1 == v.size() )
        {
            line( at, v[i] );
            break;
        }

        const CORNER& c = corners[i];

        line( at, c.a );

        if( c.arc )
        {
            const VECTOR2D ra = c.a - c.c;
            const VECTOR2D rb = c.b - c.c;
            double         a0 = std::atan2( ra.y, ra.x );
            double         a1 = std::atan2( rb.y, rb.x );
            const VECTOR2D d0 = ( v[i] - v[i - 1] ) / ( v[i] - v[i - 1] ).EuclideanNorm();
            const double   cross = ra.x * d0.y - ra.y * d0.x;   // > 0: counter-clockwise
            double         sweep = a1 - a0;

            if( cross > 0 )
            {
                while( sweep < 0 )
                    sweep += 2 * M_PI;
            }
            else
            {
                while( sweep > 0 )
                    sweep -= 2 * M_PI;
            }

            const int n = std::max( 2, (int) std::ceil( std::abs( sweep ) * c.r / step ) );

            for( int k = 0; k <= n; k++ )
            {
                const double   ang = a0 + sweep * k / n;
                const VECTOR2D p = c.c + VECTOR2D( std::cos( ang ), std::sin( ang ) ) * c.r;
                VECTOR2D       t( -std::sin( ang ), std::cos( ang ) );

                if( sweep < 0 )
                    t = -t;

                push( p, t );
            }
        }

        at = c.b;
    }

    m_length = m_arc.empty() ? 0.0 : m_arc.back();
}


VECTOR2D BRAID_RIVER_BUILD::PointAt( double aS ) const
{
    if( m_pts.empty() )
        return VECTOR2D();

    if( aS <= 0.0 )
        return m_pts.front() + m_tan.front() * aS;

    if( aS >= m_length )
        return m_pts.back() + m_tan.back() * ( aS - m_length );

    const size_t k = std::upper_bound( m_arc.begin(), m_arc.end(), aS ) - m_arc.begin();
    const double f = ( aS - m_arc[k - 1] ) / std::max( 1e-9, m_arc[k] - m_arc[k - 1] );
    return m_pts[k - 1] + ( m_pts[k] - m_pts[k - 1] ) * f;
}


VECTOR2D BRAID_RIVER_BUILD::TangentAt( double aS ) const
{
    if( m_pts.empty() )
        return VECTOR2D( 1, 0 );

    if( aS <= 0.0 )
        return m_tan.front();

    if( aS >= m_length )
        return m_tan.back();

    const size_t   k = std::upper_bound( m_arc.begin(), m_arc.end(), aS ) - m_arc.begin();
    const double   f = ( aS - m_arc[k - 1] ) / std::max( 1e-9, m_arc[k] - m_arc[k - 1] );
    const VECTOR2D t = m_tan[k - 1] * ( 1.0 - f ) + m_tan[k] * f;
    return t / t.EuclideanNorm();
}


double BRAID_RIVER_BUILD::Project( const VECTOR2D& aP, double* aAcross ) const
{
    double best = 1e300;
    double bestS = 0.0;
    double across = 0.0;

    for( size_t k = 0; k + 1 < m_pts.size(); k++ )
    {
        const VECTOR2D a = m_pts[k];
        const VECTOR2D d = m_pts[k + 1] - a;
        const double   len2 = d.SquaredEuclideanNorm();
        double         f = len2 > 0 ? ( aP - a ).Dot( d ) / len2 : 0.0;

        // The ends run on: a pad before the start projects to a negative s
        if( k > 0 )
            f = std::max( f, 0.0 );

        if( k + 2 < m_pts.size() )
            f = std::min( f, 1.0 );

        const VECTOR2D q = a + d * f;
        const double   dist = ( aP - q ).EuclideanNorm();

        if( dist < best )
        {
            best = dist;
            bestS = m_arc[k] + f * std::sqrt( len2 );
            const VECTOR2D t = d / std::sqrt( std::max( len2, 1e-9 ) );
            const VECTOR2D n( -t.y, t.x );
            across = ( aP - q ).Dot( n );
        }
    }

    if( aAcross )
        *aAcross = across;

    return bestS;
}


double BRAID_RIVER_BUILD::rawOffset( int aLane, double aS ) const
{
    const int W = m_plan ? m_plan->Width() : 1;
    double    off = ( aLane - ( W - 1 ) / 2.0 ) * m_pitch;

    if( m_bubbles.empty() )
        return off;

    // Per lane, the strongest bubble of a via standing in it here; each gap between two lanes
    // opens by the bubbles of both its lanes (two vias side by side need both)
    std::vector<double> in( W, 0.0 );

    for( const BUBBLE& b : m_bubbles )
    {
        const double x = std::abs( aS - b.m_s );

        if( x >= m_bubbleFlat + m_bubbleRamp || b.m_lane < 0 || b.m_lane >= W )
            continue;

        double bump = 1.0;

        if( x > m_bubbleFlat )
        {
            const double u = ( x - m_bubbleFlat ) / m_bubbleRamp;
            bump = 1.0 - u * u * ( 3.0 - 2.0 * u );
        }

        in[b.m_lane] = std::max( in[b.m_lane], bump );
    }

    double before = 0.0;
    double total = 0.0;

    for( int j = 0; j + 1 < W; j++ )
    {
        const double gap = m_bubble * ( in[j] + in[j + 1] );
        total += gap;

        if( j < aLane )
            before += gap;
    }

    return off + before - total / 2.0;
}


double BRAID_RIVER_BUILD::Offset( int aLane, double aS ) const
{
    if( m_table.empty() || aLane < 0 || aLane >= (int) m_table.front().size() )
        return rawOffset( aLane, aS );

    const double x = std::clamp( aS / TABLE_STEP, 0.0, (double) m_table.size() - 1.0 );
    const size_t i = std::min( (size_t) x, m_table.size() - 2 );
    const double f = x - i;
    return m_table[i][aLane] * ( 1.0 - f ) + m_table[i + 1][aLane] * f;
}


void BRAID_RIVER_BUILD::tabulate()
{
    // The lanes' offsets along the spine, then opened where they slope: two lanes a pitch
    // apart across the spine, both sloping by m, are only pitch / sqrt( 1 + m^2 ) apart across
    // themselves.  Each gap gets what its steeper lane takes from it, a few times over (the
    // opening moves the slopes a little).  The bubbles' ramps and the spine's corners never
    // made that true on their own
    m_table.clear();

    if( !m_plan || m_length <= 0.0 )
        return;

    const int    W = m_plan->Width();
    const size_t n = (size_t) std::ceil( m_length / TABLE_STEP ) + 1;
    std::vector<std::vector<double>> t( n, std::vector<double>( W ) );

    for( size_t i = 0; i < n; i++ )
    {
        for( int k = 0; k < W; k++ )
            t[i][k] = rawOffset( k, i * TABLE_STEP );
    }

    // Each gap as planned (a pitch, or more by a bubble): what it must keep across the slope
    const std::vector<std::vector<double>> planned = t;

    for( int pass = 0; pass < 6 && W > 1; pass++ )
    {
        std::vector<std::vector<double>> extra( n, std::vector<double>( W - 1, 0.0 ) );
        bool                             any = false;

        for( size_t i = 0; i < n; i++ )
        {
            const size_t a = i > 0 ? i - 1 : i;
            const size_t b = i + 1 < n ? i + 1 : i;

            if( a == b )
                continue;

            for( int j = 0; j + 1 < W; j++ )
            {
                const double m0 = ( t[b][j] - t[a][j] ) / ( ( b - a ) * TABLE_STEP );
                const double m1 = ( t[b][j + 1] - t[a][j + 1] ) / ( ( b - a ) * TABLE_STEP );
                const double m = std::max( std::abs( m0 ), std::abs( m1 ) );
                const double gap = std::max( (double) m_pitch, planned[i][j + 1] - planned[i][j] );
                const double need = gap * std::sqrt( 1.0 + m * m );
                const double have = t[i][j + 1] - t[i][j];

                if( need > have + 1.0 )
                {
                    extra[i][j] = need - have;
                    any = true;
                }
            }
        }

        if( !any )
            break;

        // Held over a ramp's length either side so the opening itself is gentle
        const int reach = (int) std::ceil( m_bubbleRamp / TABLE_STEP );

        for( int j = 0; j + 1 < W; j++ )
        {
            std::vector<double> held( n, 0.0 );

            for( size_t i = 0; i < n; i++ )
            {
                if( extra[i][j] <= 0.0 )
                    continue;

                for( int d = -reach; d <= reach; d++ )
                {
                    const long q = (long) i + d;

                    if( q < 0 || q >= (long) n )
                        continue;

                    const double u = std::abs( d ) / (double) ( reach + 1 );
                    const double w = 1.0 - u * u * ( 3.0 - 2.0 * u );
                    held[q] = std::max( held[q], extra[i][j] * w );
                }
            }

            for( size_t i = 0; i < n; i++ )
                extra[i][j] = held[i];
        }

        for( size_t i = 0; i < n; i++ )
        {
            double total = 0.0;

            for( int j = 0; j + 1 < W; j++ )
                total += extra[i][j];

            double before = 0.0;

            for( int k = 0; k < W; k++ )
            {
                t[i][k] += before - total / 2.0;

                if( k + 1 < W )
                    before += extra[i][k];
            }
        }
    }

    m_table = std::move( t );
}


VECTOR2D BRAID_RIVER_BUILD::lanePoint( int aLane, double aS ) const
{
    const VECTOR2D t = TangentAt( aS );
    return PointAt( aS ) + VECTOR2D( -t.y, t.x ) * Offset( aLane, aS );
}


double BRAID_RIVER_BUILD::WidthAt( double aS ) const
{
    if( !m_plan )
        return 0.0;

    int lo = -1, hi = -1;

    for( const BRAID_RIVER::RUN& r : m_plan->Runs() )
    {
        if( r.m_lane >= 0 && r.m_s0 <= aS && aS <= r.m_s1 )
        {
            lo = lo < 0 ? r.m_lane : std::min( lo, r.m_lane );
            hi = std::max( hi, r.m_lane );
        }
    }

    if( lo < 0 )
        return 0.0;

    return Offset( hi, aS ) - Offset( lo, aS ) + m_pitch;
}


int BRAID_RIVER_BUILD::RoomAt( double aS ) const
{
    if( m_room.empty() )
        return -1;

    size_t best = 0;

    for( size_t i = 1; i < m_room.size(); i++ )
    {
        if( std::abs( m_room[i].first - aS ) < std::abs( m_room[best].first - aS ) )
            best = i;
    }

    return m_room[best].second;
}


int BRAID_RIVER_BUILD::ViaCount() const
{
    int n = 0;

    for( const NET_RESULT& r : m_nets )
    {
        for( const PIECE& p : r.m_pieces )
            n += p.m_kind == PIECE_KIND::VIA;
    }

    return n;
}


void BRAID_RIVER_BUILD::build( const std::vector<PAD>& aPads )
{
    using SIDE = BRAID_RIVER::SIDE;

    m_nets.clear();
    m_bubbles.clear();
    m_table.clear();
    m_plan.reset();
    m_failed.clear();
    m_laneFailed.clear();
    m_problems.erase( std::remove_if( m_problems.begin(), m_problems.end(),
                                      []( const PROBLEM& p ) { return p.m_kind != "corner"; } ),
                      m_problems.end() );

    std::map<int, std::vector<int>> byNet;

    for( size_t i = 0; i < aPads.size(); i++ )
    {
        if( aPads[i].m_net >= 0 )
            byNet[aPads[i].m_net].push_back( (int) i );
    }

    const VECTOR2D t0 = TangentAt( 0.0 );
    const VECTOR2D n0( -t0.y, t0.x );
    const VECTOR2D tL = TangentAt( m_length );
    const VECTOR2D nL( -tL.y, tL.x );

    struct SIDE_CONTACT
    {
        int    m_net;
        int    m_pad;
        SIDE   m_side;
        double m_sp;     // the pad's own s
        double m_d;      // its distance from the spine
        double m_s;      // where the event stands
    };

    // ---- Room for the end fans: nested curves reaching across need length along the spine
    // (see the header).  A spine ending nearer its pads than that moves its fan into the river
    m_fanS0 = 0.0;
    m_fanS1 = m_length;

    for( bool atEnd : { false, true } )
    {
        const double   s = atEnd ? m_length : 0.0;
        const VECTOR2D t = atEnd ? tL : t0;
        const VECTOR2D n = atEnd ? nL : n0;
        const VECTOR2D at = PointAt( s );
        std::vector<std::pair<double, double>> fan;   // across, distance from the spine's end

        for( const auto& [net, pads] : byNet )
        {
            if( pads.size() < 2 || m_leftOut.count( net ) )
                continue;

            for( int pi : pads )
            {
                if( atEnd ? aPads[pi].m_atEnd : aPads[pi].m_atStart )
                {
                    const VECTOR2D d = VECTOR2D( aPads[pi].m_pos ) - at;
                    fan.emplace_back( d.Dot( n ), atEnd ? d.Dot( t ) : -d.Dot( t ) );
                    break;
                }
            }
        }

        if( fan.size() < 2 )
            continue;

        std::sort( fan.begin(), fan.end() );

        const int nf = (int) fan.size();
        double    need = 0.0;
        double    nearest = 1e18;

        for( int k = 0; k < nf; k++ )
            nearest = std::min( nearest, fan[k].second );

        for( int k = 0; k + 1 < nf; k++ )
        {
            const double g = ( fan[k + 1].first - fan[k].first + m_pitch ) / 2.0;

            if( g <= 1.05 * m_pitch )
                continue;

            const double tanMax = std::sqrt( ( g / m_pitch ) * ( g / m_pitch ) - 1.0 );
            const double d0 = std::abs( fan[k].first - ( k - ( nf - 1 ) / 2.0 ) * m_pitch );
            const double d1 = std::abs( fan[k + 1].first - ( k + 1 - ( nf - 1 ) / 2.0 ) * m_pitch );
            need = std::max( need, 2.0 * std::max( d0, d1 ) / tanMax );
        }

        need = need * 1.15 + 5e5;

        if( need <= nearest )
            continue;

        const double into = std::min( need - nearest, m_length / 3.0 );
        PROBLEM      p;
        p.m_kind = "fan room";
        p.m_at = VECTOR2I( at );

        std::ostringstream o;
        o.precision( 3 );
        o << ( atEnd ? "end" : "start" ) << " fan: " << nf << " nets spread "
          << ( fan.back().first - fan.front().first ) / 1e6 << " mm across need about "
          << need / 1e6 << " mm from their pads, the spine " << ( atEnd ? "ends " : "starts " )
          << nearest / 1e6 << " mm from them: "
          << ( m_params.m_fanRoom ? "the fan takes " : "end the spine further off by " )
          << into / 1e6 << " mm" << ( m_params.m_fanRoom ? " of the river" : "" );
        p.m_words = o.str();
        m_problems.push_back( p );

        if( m_params.m_fanRoom )
        {
            if( atEnd )
                m_fanS1 = m_length - into;
            else
                m_fanS0 = into;
        }
    }

    const double roomS0 = m_fanS0 + m_params.m_endRoom;
    const double roomS1 = m_fanS1 - m_params.m_endRoom;

    std::vector<BRAID_RIVER::NET>        planNets;
    std::map<int, std::vector<SIDE_CONTACT>> sideContacts;
    std::map<int, std::vector<SIDE_CONTACT>> crossings;

    for( const auto& [net, pads] : byNet )
    {
        NET_RESULT result;
        result.m_net = net;

        if( pads.size() < 2 )
        {
            result.m_status = "dropped";
            m_nets.push_back( result );
            continue;
        }

        if( auto it = m_leftOut.find( net ); it != m_leftOut.end() )
        {
            result.m_status = "left out";
            result.m_why = it->second;
            m_nets.push_back( result );
            continue;
        }

        BRAID_RIVER::NET           pn;
        std::vector<SIDE_CONTACT> sides;
        bool                      unreached = false;

        pn.m_net = net;

        for( int pi : pads )
        {
            const PAD&              pad = aPads[pi];
            BRAID_RIVER::CONTACT c;
            c.m_id = pi;
            c.m_eitherLayer = pad.m_eitherLayer;

            if( pad.m_atStart )
            {
                c.m_side = SIDE::START;
                c.m_across = ( VECTOR2D( pad.m_pos ) - PointAt( 0.0 ) ).Dot( n0 );
                pn.m_contacts.push_back( c );
                continue;
            }

            if( pad.m_atEnd )
            {
                c.m_side = SIDE::END;
                c.m_across = ( VECTOR2D( pad.m_pos ) - PointAt( m_length ) ).Dot( nL );
                pn.m_contacts.push_back( c );
                continue;
            }

            double     d = 0.0;
            const double sp = Project( VECTOR2D( pad.m_pos ), &d );

            if( std::abs( d ) > m_params.m_reach )
            {
                unreached = true;
                break;
            }

            // Placed by where the trace comes in to the pad from (a little way out along the
            // way it leaves the pad), not by the pad itself: pins reached from beyond them
            // then leave the river after the ones reached from before
            const SIDE     side = d < 0 ? SIDE::LEFT : SIDE::RIGHT;
            const VECTOR2D tp = TangentAt( sp );
            const VECTOR2D toRiver = side == SIDE::LEFT ? VECTOR2D( -tp.y, tp.x )
                                                        : VECTOR2D( tp.y, -tp.x );
            VECTOR2D       way = toRiver;

            if( pad.m_outward.EuclideanNorm() > 0.5 && pad.m_outward.Dot( toRiver ) > -0.2 )
                way = pad.m_outward;

            // On banks (m_bank) a pad meets the river where it stands: its foot goes straight across
            double       dq = 0.0;
            const double sq = Project( VECTOR2D( pad.m_pos ) + ( m_params.m_bank ? VECTOR2D() : way * APPROACH ),
                                       &dq );

            SIDE_CONTACT sc{ net, pi, side, sq, dq, sq };
            sides.push_back( sc );
        }

        if( unreached )
        {
            result.m_status = "unreached";
            m_nets.push_back( result );
            continue;
        }

        std::sort( sides.begin(), sides.end(),
                   []( const SIDE_CONTACT& a, const SIDE_CONTACT& b ) { return a.m_sp < b.m_sp; } );

        // All on one side, close together: not the river's
        if( pn.m_contacts.empty() && !sides.empty() )
        {
            bool oneSide = true;

            for( const SIDE_CONTACT& sc : sides )
                oneSide &= sc.m_side == sides.front().m_side;

            if( oneSide && sides.back().m_sp - sides.front().m_sp < m_params.m_localLength )
            {
                result.m_status = "local";
                m_nets.push_back( result );
                continue;
            }
        }

        // From one side to the other and nowhere else, its pads near each other along the
        // river: not a lane but a crossing, straight under the river on the back layer, two
        // vias whatever the lanes (a lane would cost about the same at its ends, and widen
        // the river for its length).  Pads far apart along it ride a lane: a crossing would
        // leave long curves outside the river, blind to what is there
        if( !m_params.m_bank && pn.m_contacts.empty() && sides.size() == 2
            && sides[0].m_side != sides[1].m_side
            && std::abs( sides[1].m_sp - sides[0].m_sp ) < m_params.m_crossLength )
        {
            const double sc = std::clamp( ( sides[0].m_sp + sides[1].m_sp ) / 2.0,
                                          roomS0, roomS1 );

            for( SIDE_CONTACT& c : sides )
                c.m_s = sc;

            result.m_status = "crossing";
            m_nets.push_back( result );
            crossings[net] = sides;
            continue;
        }

        bool hasStart = false;

        for( const BRAID_RIVER::CONTACT& c : pn.m_contacts )
            hasStart |= c.m_side == SIDE::START;

        // Where each side event stands: a peel-off leaves early, a peel-in lands late
        for( size_t k = 0; k < sides.size(); k++ )
        {
            SIDE_CONTACT& sc = sides[k];
            const bool    join = k == 0 && !hasStart;
            const double  lead = m_params.m_bank ? 0.0 : m_params.m_lead * std::abs( sc.m_d );

            sc.m_s = join ? sc.m_sp + lead : sc.m_sp - lead;
            sc.m_s = std::clamp( sc.m_s, roomS0, roomS1 );
        }

        result.m_status = "river";
        m_nets.push_back( result );
        planNets.push_back( pn );
        sideContacts[net] = sides;
    }

    // Order within a net (join, taps, leave), then the gap between events on each side
    auto keepOrder =
            [&]()
            {
                for( auto& [net, sides] : sideContacts )
                {
                    for( size_t k = 1; k < sides.size(); k++ )
                    {
                        if( sides[k].m_s < sides[k - 1].m_s + m_params.m_eventGap / 2.0 )
                            sides[k].m_s = sides[k - 1].m_s + m_params.m_eventGap / 2.0;
                    }
                }
            };

    for( int round = 0; round < 4; round++ )
    {
        keepOrder();

        for( SIDE side : { SIDE::LEFT, SIDE::RIGHT } )
        {
            std::vector<SIDE_CONTACT*> evs;

            for( auto* group : { &sideContacts, &crossings } )
            {
                for( auto& [net, sides] : *group )
                {
                    for( SIDE_CONTACT& sc : sides )
                    {
                        if( sc.m_side == side )
                            evs.push_back( &sc );
                    }
                }
            }

            // In the order of the pads' approaches along the river, not of where the leads put
            // the events: curves on one side outside the river cross unless their ends along
            // the edge come in the order of their pads.  (A join leading forward and a leave
            // leading back would otherwise swap, and their curves cross on the front layer
            // where the plan cannot see it.)  Pads level along the river (a column) keep the
            // leads' order: the farther leaves first, outside
            std::stable_sort( evs.begin(), evs.end(),
                              []( const SIDE_CONTACT* a, const SIDE_CONTACT* b )
                              {
                                  const long ka = std::lround( a->m_sp / 2e5 );
                                  const long kb = std::lround( b->m_sp / 2e5 );

                                  if( ka != kb )
                                      return ka < kb;

                                  return a->m_s < b->m_s;
                              } );

            for( size_t k = 1; k < evs.size(); k++ )
            {
                if( evs[k]->m_s < evs[k - 1]->m_s + m_params.m_eventGap )
                    evs[k]->m_s = evs[k - 1]->m_s + m_params.m_eventGap;
            }

        }

        for( auto& [net, sides] : crossings )
        {
            const double at = std::max( sides[0].m_s, sides[1].m_s );

            for( SIDE_CONTACT& sc : sides )
                sc.m_s = at;
        }
    }

    for( auto& [net, sides] : sideContacts )
    {
        for( SIDE_CONTACT& sc : sides )
        {
            if( sc.m_s > roomS1 )
            {
                PROBLEM p;
                p.m_kind = "crowded";
                p.m_net = net;
                p.m_at = VECTOR2I( aPads[sc.m_pad].m_pos );
                p.m_words = "pushed past the end room by the events before it";
                m_problems.push_back( p );
                sc.m_s = roomS1;
            }
        }
    }

    BRAID_RIVER::PARAMS pp;
    pp.m_reuseGap = m_params.m_reuseGap;
    pp.m_extraLanes = m_params.m_extraLanes;
    pp.m_freeStartOrder = m_params.m_freeStartOrder;

    // ---- Lanes the board blocks: every lane position, half a pitch apart across the spine,
    // probed along it.  The plan puts nets only in lanes clear over their intervals
    if( m_params.m_trackBlocked && m_params.m_laneProbe && !planNets.empty() )
    {
        const int       Q = 2 * ( (int) planNets.size() + m_params.m_extraLanes + 8 );
        const long long key = std::llround( m_length ) ^ ( (long long) m_pts.size() << 40 );
        auto            it = m_slotCache.find( key );

        if( it == m_slotCache.end() )
        {
            auto slots = std::make_shared<std::vector<std::vector<std::pair<double, double>>>>( 2 * Q + 1 );
            const double step = 200000.0;
            const int    n = std::max( 1, (int) std::ceil( m_length / step ) );

            for( int q = -Q; q <= Q; q++ )
            {
                std::vector<std::pair<double, double>>& out = ( *slots )[q + Q];
                const double off = q * m_pitch / 2.0;
                VECTOR2D     prev;

                for( int k = 0; k <= n; k++ )
                {
                    const double   sk = m_length * k / n;
                    const VECTOR2D t = TangentAt( sk );
                    const VECTOR2D p = PointAt( sk ) + VECTOR2D( -t.y, t.x ) * off;

                    if( k > 0 )
                    {
                        const SEG seg{ VECTOR2I( prev ), VECTOR2I( p ) };

                        if( m_params.m_trackBlocked( seg, 0, -1, nullptr ) )
                        {
                            const double a = m_length * ( k - 1 ) / n - m_pitch;
                            const double b = sk + m_pitch;

                            if( !out.empty() && out.back().second >= a )
                                out.back().second = b;
                            else
                                out.emplace_back( a, b );
                        }
                    }

                    prev = p;
                }
            }

            if( getenv( "RIVER_DEBUG" ) )
            {
                int count = 0;

                for( const auto& v : *slots )
                    count += (int) v.size();

                fprintf( stderr, "river: %d lane positions, %d blocked stretches\n", 2 * Q + 1, count );
            }

            it = m_slotCache.emplace( key, std::make_pair( Q, slots ) ).first;
        }

        const int   Qc = it->second.first;
        auto        slots = it->second.second;

        // The room: lanes the board leaves about the spine, every half mm along it
        m_room.clear();

        for( double sr = 0.0; sr <= m_length; sr += 500000.0 )
        {
            auto blocked = [&]( int q )
            {
                for( const auto& [a, b] : ( *slots )[q + Qc] )
                {
                    if( a + m_pitch <= sr + 250000.0 && sr - 250000.0 <= b - m_pitch )
                        return true;
                }

                return false;
            };

            int lanes = 0;

            if( !blocked( 0 ) )
            {
                int lo = 0, hi = 0;

                while( lo - 1 >= -Qc && !blocked( lo - 1 ) )
                    lo--;

                while( hi + 1 <= Qc && !blocked( hi + 1 ) )
                    hi++;

                lanes = ( hi - lo ) / 2 + 1;
            }

            m_room.emplace_back( sr, lanes );
        }

        auto extra = std::make_shared<std::vector<LANE_BLOCK>>( m_laneBlocks );

        if( !m_params.m_bank )
        pp.m_laneBlocked =
                [Qc, slots, extra]( int aSlot, double aS0, double aS1 )
                {
                    if( aSlot < -Qc || aSlot > Qc )
                        return true;

                    for( const LANE_BLOCK& b : *extra )
                    {
                        if( b.m_slot == aSlot && b.m_s0 <= aS1 && aS0 <= b.m_s1 )
                            return true;
                    }

                    for( const auto& [a, b] : ( *slots )[aSlot + Qc] )
                    {
                        if( a <= aS1 && aS0 <= b )
                            return true;
                    }

                    return false;
                };

        pp.m_maxExtraLanes = m_params.m_maxExtraLanes;
    }

    const std::vector<BRAID_RIVER::NET> startNets = planNets;

    auto makePlan =
            [&]()
            {
                std::vector<BRAID_RIVER::NET> nets = startNets;

                for( BRAID_RIVER::NET& pn : nets )
                {
                    for( const SIDE_CONTACT& sc : sideContacts[pn.m_net] )
                    {
                        BRAID_RIVER::CONTACT c;
                        c.m_side = sc.m_side;
                        c.m_s = sc.m_s;
                        c.m_id = sc.m_pad;
                        c.m_eitherLayer = aPads[sc.m_pad].m_eitherLayer;
                        pn.m_contacts.push_back( c );
                    }
                }

                m_plan = std::make_unique<BRAID_RIVER>( nets, m_length, pp );
                m_planInput = nets;
                m_planParams = pp;
            };

    makePlan();

    if( !m_plan->IsValid() )
        return;

    // A dive crosses under the river straight across, a strip of the back layer at its s with a
    // via at each end: dives stand a via pitch from each other (either side: their strips
    // would meet) and from the events beside them on their side (the via up at the edge).  The
    // plan says which events dive, the spacing moves them a little, the plan is made again
    // until the dives stay the dives
    const double divePitch = m_params.m_viaDiameter + m_params.m_clearance + 50000.0;

    for( int round = 0; round < 4; round++ )
    {
        std::set<int> diving;   // pad ids of diving side events

        for( const BRAID_RIVER::EVENT& e : m_plan->Events() )
        {
            if( e.m_dives && ( e.m_side == SIDE::LEFT || e.m_side == SIDE::RIGHT ) )
                diving.insert( e.m_contact );
        }

        std::vector<SIDE_CONTACT*> all;

        for( auto& [net, sides] : sideContacts )
        {
            for( SIDE_CONTACT& sc : sides )
                all.push_back( &sc );
        }

        for( auto& [net, sides] : crossings )
        {
            for( SIDE_CONTACT& sc : sides )
            {
                all.push_back( &sc );
                diving.insert( sc.m_pad );
            }
        }

        std::sort( all.begin(), all.end(),
                   []( const SIDE_CONTACT* a, const SIDE_CONTACT* b ) { return a->m_s < b->m_s; } );

        bool   moved = false;
        double lastDive = -1e18;
        int    lastDiveNet = -1;   // a crossing's two ends stand together
        std::map<SIDE, double> lastSame = { { SIDE::LEFT, -1e18 }, { SIDE::RIGHT, -1e18 } };
        std::map<SIDE, double> lastSameDive = lastSame;

        for( SIDE_CONTACT* sc : all )
        {
            const bool dives = diving.count( sc->m_pad );
            double     lo = lastSame[sc->m_side] + m_params.m_eventGap;

            lo = std::max( lo, lastSameDive[sc->m_side] + divePitch );

            if( dives )
            {
                if( sc->m_net != lastDiveNet )
                    lo = std::max( lo, lastDive + divePitch );

                lo = std::max( lo, lastSame[sc->m_side] + divePitch );
            }

            if( sc->m_s < lo - 1.0 )
            {
                sc->m_s = std::min( lo, roomS1 );
                moved = true;
            }

            lastSame[sc->m_side] = sc->m_s;

            if( dives )
            {
                lastDive = sc->m_s;
                lastDiveNet = sc->m_net;
                lastSameDive[sc->m_side] = sc->m_s;
            }
        }

        // A crossing's two ends stand at one s
        for( auto& [net, sides] : crossings )
        {
            const double at = std::max( sides[0].m_s, sides[1].m_s );

            for( SIDE_CONTACT& sc : sides )
            {
                if( sc.m_s < at - 1.0 )
                {
                    sc.m_s = at;
                    moved = true;
                }
            }
        }

        if( !moved )
            break;

        keepOrder();
        makePlan();
    }

    // Events the spacing pushed against the end room stand too near the ones before them:
    // there is no room for them (their curves, strips and vias would meet)
    std::map<int, std::string> crowded;

    {
        std::set<int> diving;

        for( const BRAID_RIVER::EVENT& e : m_plan->Events() )
        {
            if( e.m_dives && ( e.m_side == SIDE::LEFT || e.m_side == SIDE::RIGHT ) )
                diving.insert( e.m_contact );
        }

        std::vector<std::pair<const SIDE_CONTACT*, bool>> all;

        for( auto& [net, sides] : sideContacts )
        {
            for( SIDE_CONTACT& sc : sides )
                all.emplace_back( &sc, diving.count( sc.m_pad ) > 0 );
        }

        for( auto& [net, sides] : crossings )
        {
            for( SIDE_CONTACT& sc : sides )
                all.emplace_back( &sc, true );
        }

        std::stable_sort( all.begin(), all.end(),
                          []( const auto& a, const auto& b ) { return a.first->m_s < b.first->m_s; } );

        double                 lastDive = -1e18;
        int                    lastDiveNet = -1;
        std::map<SIDE, double> lastSame = { { SIDE::LEFT, -1e18 }, { SIDE::RIGHT, -1e18 } };
        std::map<SIDE, double> lastSameDive = lastSame;

        for( const auto& [sc, dives] : all )
        {
            if( crowded.count( sc->m_net ) )
                continue;

            double lo = std::max( lastSame[sc->m_side] + m_params.m_eventGap * 0.95,
                                  lastSameDive[sc->m_side] + divePitch * 0.95 );

            if( dives )
            {
                lo = std::max( lo, lastSame[sc->m_side] + divePitch * 0.95 );

                if( sc->m_net != lastDiveNet )
                    lo = std::max( lo, lastDive + divePitch * 0.95 );
            }

            if( sc->m_s < lo )
            {
                crowded[sc->m_net] = "no room for it near the end of the river (the events before "
                                     "it push it past the end room)";
                continue;
            }

            lastSame[sc->m_side] = sc->m_s;

            if( dives )
            {
                lastDive = sc->m_s;
                lastDiveNet = sc->m_net;
                lastSameDive[sc->m_side] = sc->m_s;
            }
        }
    }

    const BRAID_RIVER&         plan = *m_plan;
    const std::vector<BRAID_RIVER::EVENT>& events = plan.Events();

    // Where each fan's back-layer nets meet their lanes: a via just inside each fan's end
    const double fanViaS0 = m_fanS0 + m_bubbleFlat;
    const double fanViaS1 = m_fanS1 - m_bubbleFlat;

    // ---- Bubbles: every via standing in a lane
    for( const BRAID_RIVER::RUN& run : plan.Runs() )
    {
        for( int ei : run.m_events )
        {
            const BRAID_RIVER::EVENT& e = events[ei];

            if( !e.m_dives )
                continue;

            if( e.m_side == SIDE::START )
                m_bubbles.push_back( { fanViaS0, run.m_lane } );
            else if( e.m_side == SIDE::END )
                m_bubbles.push_back( { fanViaS1, run.m_lane } );
            else
                m_bubbles.push_back( { e.m_s, run.m_lane } );
        }
    }

    tabulate();

    const double viaR = m_params.m_viaDiameter / 2.0;
    const double clr = m_params.m_clearance;
    const double tw2 = m_widest / 2.0;      // for where things stand
    const double margin = m_params.m_margin;

    auto halfWidth =
            [&]( int aNet ) -> int
            {
                auto it = m_params.m_netWidth.find( aNet );
                return ( it == m_params.m_netWidth.end() ? m_params.m_trackWidth : it->second ) / 2;
            };

    using CAND = std::vector<PIECE>;

    // A lane's own direction at aS (the spine's, turned by the lane's slope where bubbles and
    // openings move it): curves leave and meet lanes along it, so no corner shows
    auto laneTangent =
            [&]( int aLane, double aS ) -> VECTOR2D
            {
                const double   d = 0.5 * TABLE_STEP;
                const VECTOR2D v = lanePoint( aLane, aS + d ) - lanePoint( aLane, aS - d );
                const double   l = v.EuclideanNorm();
                return l > 1.0 ? v / l : TangentAt( aS );
            };

    RIVER_COPPER copper( m_params.m_clearance + m_params.m_margin, m_params.m_viaDrill / 2,
                         m_params.m_holeToHole + m_params.m_margin );

    auto nameOf =
            [&]( int aNet ) -> std::string
            {
                if( m_params.m_netName )
                    return m_params.m_netName( aNet );

                return "net " + std::to_string( aNet );
            };

    auto at =
            []( const VECTOR2I& aP )
            {
                std::ostringstream o;
                o.setf( std::ios::fixed );
                o.precision( 2 );
                o << "(" << aP.x / 1e6 << ", " << aP.y / 1e6 << ")";
                return o.str();
            };

    auto fit =
            [&]( const std::vector<VECTOR2I>& aChords, const VECTOR2D& aIn,
                 const VECTOR2D& aOut ) -> SHAPE_LINE_CHAIN
            {
                SHAPE_LINE_CHAIN chords;

                for( const VECTOR2I& q : aChords )
                    chords.Append( q );

                if( !m_params.m_arcs || chords.PointCount() < 3 )
                    return chords;

                return BRAID_ARCS::FromChords( chords, 3000.0, 0.0, 0.35, aIn, aOut );
            };

    auto track =
            [&]( const std::vector<VECTOR2D>& aPts, int aLayer, const std::string& aWhat,
                 const VECTOR2D& aIn = VECTOR2D(), const VECTOR2D& aOut = VECTOR2D() ) -> PIECE
            {
                PIECE p;
                p.m_kind = PIECE_KIND::TRACK;
                p.m_layer = aLayer;
                p.m_what = aWhat;

                for( const VECTOR2D& q : aPts )
                {
                    const VECTOR2I r( KiROUND( q.x ), KiROUND( q.y ) );

                    if( p.m_chords.empty() || p.m_chords.back() != r )
                        p.m_chords.push_back( r );
                }

                if( p.m_chords.size() >= 2 )
                    p.m_line = fit( p.m_chords, aIn, aOut );

                return p;
            };

    auto via =
            [&]( const VECTOR2D& aAt, const std::string& aWhat ) -> PIECE
            {
                PIECE p;
                p.m_kind = PIECE_KIND::VIA;
                p.m_pos = VECTOR2I( KiROUND( aAt.x ), KiROUND( aAt.y ) );
                p.m_what = aWhat;
                return p;
            };

    auto bezier =
            []( const VECTOR2D& a, const VECTOR2D& b, const VECTOR2D& c, const VECTOR2D& d )
            {
                std::vector<VECTOR2D> pts;
                const int             n = 96;

                for( int k = 0; k <= n; k++ )
                {
                    const double u = (double) k / n;
                    const double v = 1.0 - u;
                    pts.push_back( a * ( v * v * v ) + b * ( 3 * v * v * u ) + c * ( 3 * v * u * u )
                                   + d * ( u * u * u ) );
                }

                return pts;
            };

    // A curve's end directions without hooks: the way it leaves (arrives) is kept only while
    // it points somewhat toward the other end; else it turns toward it, blended
    auto noHook =
            []( const VECTOR2D& aDir, const VECTOR2D& aFrom, const VECTOR2D& aTo,
                const VECTOR2D& aFallback )
            {
                const VECTOR2D d = aTo - aFrom;
                const double   len = d.EuclideanNorm();

                if( len < 1.0 || aDir.EuclideanNorm() < 0.5 )
                    return aDir;

                const VECTOR2D u = d / len;
                const double   along = aDir.Dot( u );

                if( along >= 0.25 )
                    return aDir;

                VECTOR2D v = aDir * std::max( 0.0, along ) + aFallback;
                const double l = v.EuclideanNorm();
                return l > 1e-6 ? v / l : u;
            };

    // Curves bent aside to pass what is in the way: through a point beside the middle of the
    // straight way, aD across it, two cubics meeting there smoothly.  Offsets both ways, near
    // first
    const std::vector<double> bends = m_params.m_detours
                                              ? std::vector<double>{ 6e5, -6e5, 1.2e6, -1.2e6, 2e6, -2e6, 3e6, -3e6 }
                                              : std::vector<double>{};

    auto bent =
            [&]( const VECTOR2D& aA, const VECTOR2D& aLeave, const VECTOR2D& aP,
                 const VECTOR2D& aArrive, double aD )
            {
                const VECTOR2D d = aP - aA;
                const double   len = std::max( 1.0, d.EuclideanNorm() );
                const VECTOR2D u = d / len;
                const VECTOR2D nn( -u.y, u.x );
                const VECTOR2D M = aA + d * 0.5 + nn * aD;
                const double   h = 0.3 * len;
                const VECTOR2D arrive = noHook( aArrive, aP, M, ( M - aP ) / std::max( 1.0, ( M - aP ).EuclideanNorm() ) );
                std::vector<VECTOR2D> pts = bezier( aA, aA + aLeave * h, M - u * h * 0.8, M );
                std::vector<VECTOR2D> two = bezier( M, M + u * h * 0.8, aP + arrive * h, aP );
                pts.insert( pts.end(), two.begin() + 1, two.end() );
                return pts;
            };

    // Is every piece clear of the board and of the river's other nets?  aWhy: why not
    VECTOR2I failedAt;   // where the last check that failed did

    auto clean =
            [&]( const CAND& aCand, int aNet, std::string& aWhy ) -> bool
            {
                for( const PIECE& p : aCand )
                {
                    std::string what;

                    if( p.m_kind == PIECE_KIND::VIA )
                    {
                        if( m_params.m_viaBlocked && m_params.m_viaBlocked( p.m_pos, aNet, &what ) )
                        {
                            aWhy = p.m_what + " at " + at( p.m_pos ) + " meets " + what;
                            return false;
                        }

                        std::string how;
                        const int   o = copper.Clash( { aNet, -1, SEG( p.m_pos, p.m_pos ),
                                                        (int) viaR }, &how );

                        if( o >= 0 )
                        {
                            aWhy = p.m_what + " at " + at( p.m_pos ) + " meets " + nameOf( o )
                                   + "'s " + how;
                            return false;
                        }

                        continue;
                    }

                    for( size_t k = 0; k + 1 < p.m_chords.size(); k++ )
                    {
                        const SEG seg( p.m_chords[k], p.m_chords[k + 1] );

                        if( m_params.m_trackBlocked
                            && m_params.m_trackBlocked( seg, p.m_layer, aNet, &what ) )
                        {
                            failedAt = seg.A;
                            aWhy = p.m_what + std::string( p.m_layer ? " (back)" : " (front)" )
                                   + " at " + at( seg.A ) + " meets " + what;
                            return false;
                        }

                        std::string how;
                        const int   o = copper.Clash( { aNet, p.m_layer, seg, halfWidth( aNet ) }, &how );

                        if( o >= 0 )
                        {
                            failedAt = seg.A;
                            aWhy = p.m_what + std::string( p.m_layer ? " (back)" : " (front)" )
                                   + " at " + at( seg.A ) + " meets " + nameOf( o ) + "'s "
                                   + how;
                            return false;
                        }
                    }
                }

                return true;
            };

    auto commit =
            [&]( const CAND& aCand, int aNet, NET_RESULT& aRes )
            {
                for( const PIECE& p : aCand )
                {
                    if( p.m_kind == PIECE_KIND::VIA )
                    {
                        copper.Add( { aNet, -1, SEG( p.m_pos, p.m_pos ), (int) viaR } );
                    }
                    else
                    {
                        for( size_t k = 0; k + 1 < p.m_chords.size(); k++ )
                        {
                            copper.Add( { aNet, p.m_layer, SEG( p.m_chords[k], p.m_chords[k + 1] ),
                                          halfWidth( aNet ) } );
                        }
                    }

                    aRes.m_pieces.push_back( p );
                }
            };

    // The first clean candidate, committed; false (aWhy: the first one's reason) when none is
    auto choose =
            [&]( const std::vector<CAND>& aCands, int aNet, NET_RESULT& aRes,
                 std::string& aWhy ) -> bool
            {
                std::string first;

                for( const CAND& c : aCands )
                {
                    std::string why;

                    if( clean( c, aNet, why ) )
                    {
                        commit( c, aNet, aRes );
                        return true;
                    }

                    if( first.empty() )
                        first = why;
                }

                aWhy = first.empty() ? "no way to draw it" : first;

                // For finding out why: the first candidate drawn all the same, and said
                if( m_params.m_drawDirty && !aCands.empty() )
                {
                    PROBLEM p;
                    p.m_kind = "drawn dirty";
                    p.m_net = aNet;
                    p.m_words = aWhy;
                    m_problems.push_back( p );
                    commit( aCands.front(), aNet, aRes );
                    return true;
                }

                return false;
            };

    // The pad's way toward the river: its own axis when that faces the river, else straight
    auto departure =
            [&]( const PAD& aPad, SIDE aSide, double aSp ) -> VECTOR2D
            {
                const VECTOR2D t = TangentAt( aSp );
                const VECTOR2D n( -t.y, t.x );
                const VECTOR2D toRiver = aSide == SIDE::LEFT ? n : -n;

                if( aPad.m_outward.EuclideanNorm() > 0.5 && aPad.m_outward.Dot( toRiver ) > -0.2 )
                    return aPad.m_outward;

                return toRiver;
            };

    // Half the pad's extent along aDir
    auto halfAlong =
            []( const PAD& aPad, const VECTOR2D& aDir )
            {
                const VECTOR2D ax( std::cos( aPad.m_orient ), -std::sin( aPad.m_orient ) );
                const VECTOR2D ay( -ax.y, ax.x );
                return std::abs( aDir.Dot( ax ) ) * aPad.m_size.x / 2.0
                       + std::abs( aDir.Dot( ay ) ) * aPad.m_size.y / 2.0;
            };

    // Spots for the via up beside an SMD pad: out along its way first, then turned off it
    auto viaSpots =
            [&]( const PAD& aPad, const VECTOR2D& aWay ) -> std::vector<VECTOR2D>
            {
                std::vector<VECTOR2D> spots;
                const VECTOR2D        P( aPad.m_pos );

                for( double grow : { 1.0, 1.5 } )
                {
                    for( double deg : { 0.0, 35.0, -35.0, 70.0, -70.0 } )
                    {
                        const double   a = deg * M_PI / 180.0;
                        const VECTOR2D d( aWay.x * std::cos( a ) - aWay.y * std::sin( a ),
                                          aWay.x * std::sin( a ) + aWay.y * std::cos( a ) );
                        const double   r = halfAlong( aPad, d ) + viaR + clr + margin + 20000.0;
                        spots.push_back( P + d * ( r * grow ) );
                    }
                }

                return spots;
            };

    // From aQ (leaving along aOut) on the back layer to aPad: to a through-hole pad itself,
    // else to a via beside it and a stub up into it.  aNormal: across the river there
    auto backTails =
            [&]( const VECTOR2D& aQ, const VECTOR2D& aOut, const VECTOR2D& aNormal,
                 const PAD& aPad, const VECTOR2D& aWay, const std::string& aWhat,
                 double aHandle ) -> std::vector<CAND>
            {
                std::vector<CAND> out;
                const VECTOR2D    P( aPad.m_pos );

                auto curveTo =
                        [&]( const VECTOR2D& aTo, const VECTOR2D& aArrive )
                        {
                            const double dist = ( aTo - aQ ).EuclideanNorm();
                            const double hq = aHandle * dist;
                            const double hp = std::min( hq, std::abs( ( aTo - aQ ).Dot( aNormal ) ) * 0.6 + 1e5 );
                            const VECTOR2D arrive = noHook( aArrive, aTo, aQ, ( aQ - aTo ) / std::max( 1.0, dist ) );
                            return bezier( aQ, aQ + aOut * hq, aTo + arrive * hp, aTo );
                        };

                if( aPad.m_eitherLayer )
                {
                    out.push_back( { track( curveTo( P, aWay ), 1, aWhat, aOut ) } );

                    for( double d : bends )
                        out.push_back( { track( bent( aQ, aOut, P, aWay, d ), 1, aWhat, aOut ) } );

                    return out;
                }

                const std::vector<VECTOR2D> spots = viaSpots( aPad, aWay );

                for( const VECTOR2D& V : spots )
                {
                    const VECTOR2D up = ( V - P ) / std::max( 1.0, ( V - P ).EuclideanNorm() );
                    out.push_back( { track( curveTo( V, up ), 1, aWhat, aOut ), via( V, "via up" ),
                                     track( { V, P }, 0, aWhat ) } );
                }

                for( size_t k = 0; k < std::min<size_t>( 3, spots.size() ); k++ )
                {
                    const VECTOR2D& V = spots[k];
                    const VECTOR2D  up = ( V - P ) / std::max( 1.0, ( V - P ).EuclideanNorm() );

                    for( double d : bends )
                    {
                        out.push_back( { track( bent( aQ, aOut, V, up, d ), 1, aWhat, aOut ),
                                         via( V, "via up" ), track( { V, P }, 0, aWhat ) } );
                    }
                }

                return out;
            };

    // The outermost lane in use on a side at aS, not aNet's; -1 when none
    auto outermost =
            [&]( double aS, bool aLeft, int aNet ) -> int
            {
                int best = -1;

                for( const BRAID_RIVER::RUN& r : plan.Runs() )
                {
                    if( r.m_net == aNet || r.m_lane < 0 || r.m_s0 > aS || aS > r.m_s1 )
                        continue;

                    if( best < 0 || ( aLeft ? r.m_lane < best : r.m_lane > best ) )
                        best = r.m_lane;
                }

                return best;
            };

    std::map<int, NET_RESULT*> resultOf;

    for( NET_RESULT& r : m_nets )
        resultOf[r.m_net] = &r;

    auto fail =
            [&]( int aNet, const std::string& aWhy )
            {
                if( m_failed.count( aNet ) )
                    return;

                NET_RESULT& res = *resultOf[aNet];
                m_failed[aNet] = aWhy;
                copper.Remove( aNet );
                res.m_pieces.clear();
                res.m_status = "left out";
                res.m_why = aWhy;
            };

    const std::vector<double> handles = { m_params.m_peelHandle, 0.3, 0.65, 0.2 };

    for( const auto& [net, why] : crowded )
    {
        if( resultOf.count( net ) )
            fail( net, why );
    }

    // The corner where a bank foot turns into its lane's end: as round as the foot is long
    // allows, no more than half a millimetre
    auto bankCorner =
            [&]( const BRAID_RIVER::EVENT& aE ) -> double
            {
                const BRAID_RIVER::RUN* r = plan.RunOf( aE.m_net );
                const VECTOR2D          A = lanePoint( r ? std::max( 0, r->m_lane ) : 0, aE.m_s );
                const double      len = ( VECTOR2D( aPads[aE.m_contact].m_pos ) - A ).EuclideanNorm();
                return std::max( 0.0, std::min( 5e5, 0.45 * len ) );
            };

    // ---- Lanes first: the river itself
    for( const BRAID_RIVER::RUN& run : plan.Runs() )
    {
        if( m_failed.count( run.m_net ) )
            continue;

        if( run.m_lane < 0 )
        {
            fail( run.m_net, "no lane free of the board along its run "
                             + at( VECTOR2I( PointAt( run.m_s0 ) ) ) + " to "
                             + at( VECTOR2I( PointAt( run.m_s1 ) ) ) );
            continue;
        }

        NET_RESULT& res = *resultOf[run.m_net];

        double laneS0 = run.m_s0;
        double laneS1 = run.m_s1;

        // Cut the lane at every tap so the branch meets a vertex
        std::vector<double> cuts;

        for( int ei : run.m_events )
        {
            const BRAID_RIVER::EVENT& e = events[ei];

            if( e.m_side == SIDE::START )
                laneS0 = e.m_dives ? fanViaS0 : m_fanS0;
            else if( e.m_side == SIDE::END )
                laneS1 = e.m_dives ? fanViaS1 : m_fanS1;
            else if( e.m_kind == BRAID_RIVER::EVENT_KIND::TAP )
                cuts.push_back( e.m_s );
            else if( m_params.m_bank && !e.m_dives )
            {
                // A bank foot meets its lane's end round a small corner: the lane stops short
                const double r = bankCorner( e );

                if( e.m_kind == BRAID_RIVER::EVENT_KIND::JOIN )
                    laneS0 = e.m_s + r;
                else
                    laneS1 = e.m_s - r;
            }
        }

        cuts.push_back( laneS0 );
        cuts.push_back( laneS1 );
        std::sort( cuts.begin(), cuts.end() );

        CAND lane;

        for( size_t k = 0; k + 1 < cuts.size(); k++ )
        {
            const double a = cuts[k];
            const double b = cuts[k + 1];

            if( b - a < 1000.0 )
                continue;

            std::vector<VECTOR2D> pts;
            const int             n = std::max( 1, (int) std::ceil( ( b - a ) / m_params.m_step ) );

            for( int j = 0; j <= n; j++ )
                pts.push_back( lanePoint( run.m_lane, a + ( b - a ) * j / n ) );

            lane.push_back( track( pts, 0, "lane", laneTangent( run.m_lane, a ),
                                   laneTangent( run.m_lane, b ) ) );
        }

        std::string why;

        if( clean( lane, run.m_net, why ) || m_params.m_drawDirty )
        {
            commit( lane, run.m_net, res );
        }
        else
        {
            // Its lane's position is blocked there: the next round plans around it, the net
            // kept (it is left out only when a round finds nothing else wrong with it)
            const double sAt = Project( VECTOR2D( failedAt ), nullptr );
            const int    slot = 2 * run.m_lane - ( plan.Width() - 1 );
            m_laneBlocks.push_back( { slot, sAt - 1.5 * m_pitch, sAt + 1.5 * m_pitch } );
            m_laneFailed.insert( run.m_net );
            fail( run.m_net, "its lane: " + why );
        }
    }

    // ---- The events: those with a via in a lane, the fans, then the side events, each
    // nearest the river first
    struct JOB
    {
        const BRAID_RIVER::RUN* m_run;
        int                     m_event;
        int                     m_class;
        double                  m_key;
    };

    std::vector<JOB> jobs;

    for( const BRAID_RIVER::RUN& run : plan.Runs() )
    {
        for( int ei : run.m_events )
        {
            const BRAID_RIVER::EVENT& e = events[ei];
            const bool                fan = e.m_side == SIDE::START || e.m_side == SIDE::END;
            double                    d = 0.0;

            if( fan )
                d = std::abs( ( VECTOR2D( aPads[e.m_contact].m_pos ) - PointAt( e.m_side == SIDE::END ? m_length : 0.0 ) ).Dot( e.m_side == SIDE::END ? nL : n0 ) );
            else
                Project( VECTOR2D( aPads[e.m_contact].m_pos ), &d );

            // What stands in a lane (a dive's via, a back fan's) is fixed where the plan put
            // it; the curves have choices.  So the vias first, then the fans, then the rest
            jobs.push_back( { &run, ei, e.m_dives ? 0 : fan ? 1 : 2, std::abs( d ) } );
        }
    }

    // Order 0: nearest the river first; 1: farthest first; 2: along the river
    const int order = m_order;

    std::stable_sort( jobs.begin(), jobs.end(),
                      [&]( const JOB& a, const JOB& b )
                      {
                          if( a.m_class != b.m_class )
                              return a.m_class < b.m_class;

                          if( order == 2 )
                              return events[a.m_event].m_s < events[b.m_event].m_s;

                          return order == 1 ? a.m_key > b.m_key : a.m_key < b.m_key;
                      } );

    for( const JOB& job : jobs )
    {
        const BRAID_RIVER::RUN&   run = *job.m_run;
        const BRAID_RIVER::EVENT& e = events[job.m_event];

        if( m_failed.count( run.m_net ) )
            continue;

        NET_RESULT&    res = *resultOf[run.m_net];
        const PAD&     pad = aPads[e.m_contact];
        const VECTOR2D P( pad.m_pos );
        std::vector<CAND> cands;
        std::string    why;

        if( e.m_side == SIDE::START || e.m_side == SIDE::END )
        {
            const bool atEnd = e.m_side == SIDE::END;

            if( e.m_unresolved )
            {
                fail( run.m_net, std::string( "crosses the " ) + ( atEnd ? "end" : "start" )
                                         + " fan on both layers" );
                continue;
            }

            const double   s = atEnd ? ( e.m_dives ? fanViaS1 : m_fanS1 )
                                     : ( e.m_dives ? fanViaS0 : m_fanS0 );
            const VECTOR2D A = lanePoint( run.m_lane, s );
            const VECTOR2D t = TangentAt( s );
            const VECTOR2D lt = laneTangent( run.m_lane, s );
            const VECTOR2D away = atEnd ? lt : -lt;   // from the lane toward the pad
            VECTOR2D       way = -away;              // from the pad toward the river

            if( pad.m_outward.EuclideanNorm() > 0.5 && pad.m_outward.Dot( way ) > -0.2 )
                way = pad.m_outward;

            // Handles along the spine only: every fan curve then has the same profile along
            // it, so curves in order across stay in order (nested), whatever their reach
            for( double hf : { 0.5, 0.35, 0.7 } )
            {
                auto curve =
                        [&]( const VECTOR2D& aTo )
                        {
                            const double h = std::max( 1e6, hf * std::abs( ( aTo - A ).Dot( t ) ) );
                            const VECTOR2D along = atEnd ? t : -t;
                            return bezier( A, A + away * h, aTo - along * h, aTo );
                        };

                if( !e.m_dives )
                {
                    cands.push_back( { track( curve( P ), 0, "fan", away ) } );
                    continue;
                }

                if( pad.m_eitherLayer )
                {
                    cands.push_back( { via( A, "fan via" ), track( curve( P ), 1, "fan", away ) } );
                    continue;
                }

                for( const VECTOR2D& V : viaSpots( pad, way ) )
                {
                    cands.push_back( { via( A, "fan via" ), track( curve( V ), 1, "fan", away ),
                                       via( V, "via up" ), track( { V, P }, 0, "fan" ) } );
                }
            }

            if( !choose( cands, run.m_net, res, why ) )
                fail( run.m_net, std::string( atEnd ? "end" : "start" ) + " fan to " + pad.m_name
                                         + ": " + why );

            continue;
        }

        const bool     left = e.m_side == SIDE::LEFT;
        const bool     join = e.m_kind == BRAID_RIVER::EVENT_KIND::JOIN;
        const bool     tap = e.m_kind == BRAID_RIVER::EVENT_KIND::TAP;
        const VECTOR2D A = lanePoint( run.m_lane, e.m_s );
        const VECTOR2D t = TangentAt( e.m_s );
        const VECTOR2D n( -t.y, t.x );
        const VECTOR2D out = left ? -n : n;
        double         dPad = 0.0;
        const double   sp = Project( P, &dPad );
        const VECTOR2D b = departure( pad, e.m_side, sp );
        const VECTOR2D lt = laneTangent( run.m_lane, e.m_s );

        // Along the lane while the pad is ahead that way, else turning out of the river (a pad
        // behind a peel-off, a tap's pad either way)
        const VECTOR2D away = noHook( tap && ( P - A ).Dot( lt ) < 0 ? -lt : join ? -lt : lt, A, P,
                                      left ? VECTOR2D( t.y, -t.x ) : VECTOR2D( -t.y, t.x ) );
        const VECTOR2D awayRaw = join ? -lt : lt;   // the old way, hooks and all: a last resort
        const std::string what = join ? "peel-in" : tap ? "tap" : "peel-off";

        // Beyond the river's edge here: past the outermost lane in use on this side
        const int      o = outermost( e.m_s, left, e.m_dives ? run.m_net : -1 );
        const double   edge = o < 0 ? Offset( run.m_lane, e.m_s ) : Offset( o, e.m_s );
        const double   qOff = edge + ( left ? -1.0 : 1.0 ) * ( viaR + clr + tw2 + margin + 30000.0 );
        const VECTOR2D Q = PointAt( e.m_s ) + n * qOff;

        auto curveFrom =
                [&]( const VECTOR2D& aFrom, const VECTOR2D& aLeave, double aHf, bool aRaw = false )
                {
                    const double dist = ( P - aFrom ).EuclideanNorm();
                    const double h1 = aHf * dist;
                    const double h2 = std::min( aHf * dist, std::abs( ( P - aFrom ).Dot( n ) ) * 0.6 + 1e5 );
                    const VECTOR2D arrive = aRaw ? b : noHook( b, P, aFrom, ( aFrom - P ) / std::max( 1.0, dist ) );
                    return bezier( aFrom, aFrom + aLeave * h1, P + arrive * h2, P );
                };

        if( m_params.m_bank )
        {
            // On banks: a straight foot from the lane to the pad, round a small corner into a
            // lane's end; under occupied lanes a straight strip on the back.  A foot the board
            // blocks: a via beside the pad, the back layer straight to the river
            const VECTOR2D u = ( P - A ) / std::max( 1.0, ( P - A ).EuclideanNorm() );
            VECTOR2D       anchor = A;

            if( !e.m_dives )
            {
                if( tap )
                {
                    cands.push_back( { track( { A, P }, 0, what ) } );
                }
                else
                {
                    const double   r = bankCorner( e );
                    const VECTOR2D L = lanePoint( run.m_lane, join ? e.m_s + r : e.m_s - r );
                    const VECTOR2D F = A + u * r;
                    std::vector<VECTOR2D> pts = bezier( L, L + ( A - L ) * 0.55, F + ( A - F ) * 0.55, F );
                    pts.push_back( P );
                    cands.push_back( { track( pts, 0, what ) } );
                    anchor = L;
                }

                for( const VECTOR2D& V : viaSpots( pad, b ) )
                {
                    cands.push_back( { track( { anchor, Q }, 0, what ), via( Q, "via down" ),
                                       track( { Q, V }, 1, what ), via( V, "via up" ),
                                       track( { V, P }, 0, what ) } );
                }
            }
            else
            {
                if( pad.m_eitherLayer )
                    cands.push_back( { via( A, "dive via" ), track( { A, P }, 1, what ) } );
                else
                    cands.push_back( { via( A, "dive via" ), track( { A, Q }, 1, what ), via( Q, "dive via" ),
                                       track( { Q, P }, 0, what ) } );

                for( const VECTOR2D& V : viaSpots( pad, b ) )
                {
                    cands.push_back( { via( A, "dive via" ), track( { A, V }, 1, what ), via( V, "via up" ),
                                       track( { V, P }, 0, what ) } );
                }
            }
        }
        else if( !e.m_dives )
        {
            for( double hf : handles )
                cands.push_back( { track( curveFrom( A, away, hf ), 0, what, away ) } );

            for( double d : bends )
                cands.push_back( { track( bent( A, away, P, b, d ), 0, what, away ) } );

            for( double hf : handles )
                cands.push_back( { track( curveFrom( A, awayRaw, hf, true ), 0, what, awayRaw ) } );

            // Else out of the river by a stub, down beyond its edge, the back layer to the pad
            for( double hf : { m_params.m_peelHandle, 0.3 } )
            {
                for( CAND tail : backTails( Q, out, n, pad, b, what, hf ) )
                {
                    CAND c = { track( { A, Q }, 0, what ), via( Q, "via down" ) };
                    c.insert( c.end(), tail.begin(), tail.end() );
                    cands.push_back( c );
                }
            }
        }
        else
        {
            // A dive: straight across under the lanes outside it, a strip of the back layer
            // at its own s (the channel router's vertical layer), up by a via beyond the edge,
            // and from there a curve out to the pad
            for( double hf : handles )
            {
                if( pad.m_eitherLayer )
                {
                    cands.push_back( { via( A, "dive via" ), track( { A, Q }, 1, what ),
                                       track( curveFrom( Q, out, hf ), 1, what, out ) } );
                }
                else
                {
                    cands.push_back( { via( A, "dive via" ), track( { A, Q }, 1, what ),
                                       via( Q, "dive via" ),
                                       track( curveFrom( Q, out, hf ), 0, what, out ) } );
                }
            }

            for( double d : bends )
            {
                if( pad.m_eitherLayer )
                {
                    cands.push_back( { via( A, "dive via" ), track( { A, Q }, 1, what ),
                                       track( bent( Q, out, P, b, d ), 1, what, out ) } );
                }
                else
                {
                    cands.push_back( { via( A, "dive via" ), track( { A, Q }, 1, what ),
                                       via( Q, "dive via" ), track( bent( Q, out, P, b, d ), 0, what, out ) } );
                }
            }

            // Else the strip and on along the back layer to beside the pad
            if( !pad.m_eitherLayer )
            {
                for( double hf : { m_params.m_peelHandle, 0.3 } )
                {
                    for( CAND tail : backTails( Q, out, n, pad, b, what, hf ) )
                    {
                        CAND c = { via( A, "dive via" ), track( { A, Q }, 1, what ) };
                        c.insert( c.end(), tail.begin(), tail.end() );
                        cands.push_back( c );
                    }
                }
            }
        }

        if( choose( cands, run.m_net, res, why ) )
            continue;

        if( tap )
        {
            PROBLEM p;
            p.m_kind = "tap left out";
            p.m_net = run.m_net;
            p.m_at = pad.m_pos;
            p.m_words = "tap to " + pad.m_name + ": " + why;
            m_problems.push_back( p );
            res.m_why += ( res.m_why.empty() ? "" : "; " ) + p.m_words;
            continue;
        }

        fail( run.m_net, what + " to " + pad.m_name + ": " + why );
    }

    // ---- Crossings: a strip straight under the river at their s, a via each side beyond
    // the outermost lane in use there, curves out to the pads
    for( const auto& [net, sides] : crossings )
    {
        if( m_failed.count( net ) )
            continue;

        NET_RESULT&    res = *resultOf[net];
        const double   sc = sides[0].m_s;
        const VECTOR2D t = TangentAt( sc );
        const VECTOR2D n( -t.y, t.x );
        const int      lo = outermost( sc, true, -1 );
        const double   reachOut = viaR + clr + tw2 + margin + 30000.0;
        const double   offL = ( lo < 0 ? 0.0 : Offset( lo, sc ) ) - reachOut;
        const int      hi = outermost( sc, false, -1 );
        const double   offR = ( hi < 0 ? 0.0 : Offset( hi, sc ) ) + reachOut;

        std::vector<VECTOR2D> ends;
        CAND                  all;
        std::string           why;
        bool                  ok = true;

        for( const SIDE_CONTACT& c : sides )
            ends.push_back( PointAt( sc ) + n * ( c.m_side == SIDE::LEFT ? offL : offR ) );

        CAND strip = { track( ends, 1, "crossing" ) };

        if( !clean( strip, net, why ) )
            ok = false;

        all = strip;

        for( size_t k = 0; k < sides.size() && ok; k++ )
        {
            const SIDE_CONTACT& c = sides[k];
            const bool          left = c.m_side == SIDE::LEFT;
            const PAD&          pad = aPads[c.m_pad];
            const VECTOR2D      P( pad.m_pos );
            const VECTOR2D      Q = ends[k];
            const VECTOR2D      out = left ? -n : n;
            double              dPad = 0.0;
            const double        sp = Project( P, &dPad );
            const VECTOR2D      b = departure( pad, c.m_side, sp );
            std::vector<CAND>   cands;

            for( double hf : handles )
            {
                const double   dist = ( P - Q ).EuclideanNorm();
                const double   hq = hf * dist;
                const double   hp = std::min( hq, std::abs( ( P - Q ).Dot( n ) ) * 0.6 + 1e5 );
                const auto     pts = bezier( Q, Q + out * hq, P + b * hp, P );

                if( pad.m_eitherLayer )
                    cands.push_back( { track( pts, 1, "crossing", out ) } );
                else
                    cands.push_back( { via( Q, "crossing via" ), track( pts, 0, "crossing", out ) } );
            }

            if( !pad.m_eitherLayer )
            {
                for( CAND tail : backTails( Q, out, n, pad, b, "crossing", m_params.m_peelHandle ) )
                    cands.push_back( tail );
            }

            bool found = false;

            for( const CAND& cand : cands )
            {
                std::string w;

                if( clean( cand, net, w ) )
                {
                    all.insert( all.end(), cand.begin(), cand.end() );
                    found = true;
                    break;
                }

                if( why.empty() )
                    why = w;
            }

            ok = found;
        }

        if( ok )
            commit( all, net, res );
        else
            fail( net, "crossing: " + why );
    }

    for( const auto& [net, why] : m_failed )
    {
        PROBLEM p;
        p.m_kind = "left out";
        p.m_net = net;
        p.m_words = why;
        m_problems.push_back( p );
    }
}

std::vector<BRAID_RIVER_BUILD::SWAP>
BRAID_RIVER_BUILD::SwapAdvice( const std::vector<std::vector<int>>& aGroups, bool aSequence,
                               int aMax ) const
{
    std::vector<SWAP> out;

    if( !m_plan || !m_plan->IsValid() || m_planInput.empty() )
        return out;

    // Screened with few improving rounds, the best then planned in full
    BRAID_RIVER::PARAMS fast = m_planParams;
    fast.m_improveRounds = std::min( fast.m_improveRounds, 4 );

    auto viasOf =
            [&]( const std::vector<BRAID_RIVER::NET>& aNets, bool aFast = false ) -> int
            {
                BRAID_RIVER r( aNets, m_length, aFast ? fast : m_planParams );
                return r.IsValid() ? r.ViaCount() : std::numeric_limits<int>::max();
            };

    // Where each pad's contact is in a plan's input
    auto locate =
            []( const std::vector<BRAID_RIVER::NET>& aNets, int aPad, int& aNet, int& aContact )
            {
                for( size_t i = 0; i < aNets.size(); i++ )
                {
                    for( size_t k = 0; k < aNets[i].m_contacts.size(); k++ )
                    {
                        if( aNets[i].m_contacts[k].m_id == aPad )
                        {
                            aNet = (int) i;
                            aContact = (int) k;
                            return true;
                        }
                    }
                }

                return false;
            };

    // aNets with the nets of pads aA and aB exchanged: each net takes the other's contact
    auto swapped =
            [&]( std::vector<BRAID_RIVER::NET> aNets, int aA, int aB, bool& aOk )
            {
                int na, ca, nb, cb;
                aOk = locate( aNets, aA, na, ca ) && locate( aNets, aB, nb, cb ) && na != nb;

                if( aOk )
                    std::swap( aNets[na].m_contacts[ca], aNets[nb].m_contacts[cb] );

                return aNets;
            };

    std::vector<BRAID_RIVER::NET> cur = m_planInput;
    int                           curVias = viasOf( cur );
    std::set<int>                 used;   // a pad swapped once stays (a sequence)

    for( int step = 0; step < std::max( 1, aMax ); step++ )
    {
        std::vector<SWAP> ranked;

        for( const std::vector<int>& group : aGroups )
        {
            for( size_t i = 0; i < group.size(); i++ )
            {
                for( size_t j = i + 1; j < group.size(); j++ )
                {
                    if( aSequence && ( used.count( group[i] ) || used.count( group[j] ) ) )
                        continue;

                    bool ok = false;
                    std::vector<BRAID_RIVER::NET> trial = swapped( cur, group[i], group[j], ok );

                    if( !ok )
                        continue;

                    const int after = viasOf( trial, true );

                    if( after >= curVias + 2 )
                        continue;

                    int na, ca, nb, cb;
                    locate( cur, group[i], na, ca );
                    locate( cur, group[j], nb, cb );
                    ranked.push_back( { group[i], group[j], cur[na].m_net, cur[nb].m_net, curVias,
                                        after } );
                }
            }
        }

        std::stable_sort( ranked.begin(), ranked.end(),
                          []( const SWAP& a, const SWAP& b ) { return a.m_after < b.m_after; } );

        // The screen's best, planned in full
        const size_t keep = std::min( ranked.size(), (size_t) ( aSequence ? 6 : 3 * std::max( 1, aMax ) ) );
        ranked.resize( keep );

        for( SWAP& w : ranked )
        {
            bool ok = false;
            w.m_after = viasOf( swapped( cur, w.m_padA, w.m_padB, ok ) );
        }

        ranked.erase( std::remove_if( ranked.begin(), ranked.end(),
                                      [&]( const SWAP& w ) { return w.m_after >= curVias; } ),
                      ranked.end() );

        std::stable_sort( ranked.begin(), ranked.end(),
                          []( const SWAP& a, const SWAP& b ) { return a.m_after < b.m_after; } );

        if( !aSequence )
        {
            if( (int) ranked.size() > aMax )
                ranked.resize( aMax );

            return ranked;
        }

        if( ranked.empty() )
            break;

        const SWAP& best = ranked.front();
        bool        ok = false;
        cur = swapped( cur, best.m_padA, best.m_padB, ok );
        curVias = best.m_after;
        used.insert( best.m_padA );
        used.insert( best.m_padB );
        out.push_back( best );
    }

    return out;
}

} // namespace PNS
