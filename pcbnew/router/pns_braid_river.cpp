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
#include <numeric>
#include <sstream>

namespace PNS {

namespace
{

constexpr double EPS = 1e-9;

/// How far out of a pad its approach is taken (IU), for where its event stands.
constexpr double APPROACH = 2e6;

/// Lanes this much (IU) further apart than the clearance asks.
constexpr int LANE_MARGIN = 15000;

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
    m_width = m_gappedDensity + std::max( 0, m_params.m_extraLanes );

    // Two starts: the START nets in their order across the start, and free.  The better wins
    std::vector<int> lane = solve( true );
    int              best = cost( lane, false );
    m_greedyCost = m_lastGreedy;

    if( m_params.m_freeStartOrder )
    {
        std::vector<int> other = solve( false );
        const int        c = cost( other, false );

        if( c < best )
        {
            lane = other;
            best = c;
            m_greedyCost = m_lastGreedy;
        }
    }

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
            if( m_items[i].m_s0 <= mid && mid <= m_items[i].m_s1 )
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
        // in order); a safety net all the same
        if( best < 0 )
        {
            for( int l = 0; l < m_width && best < 0; l++ )
            {
                if( fits( lane, i, l ) )
                    best = l;
            }

            if( best < 0 )
                best = m_width++;
        }

        lane[i] = best;

        if( start )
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

                if( li == lj )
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
            continue;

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


std::vector<int> BRAID_RIVER::NetsAt( double aS ) const
{
    std::vector<std::pair<int, int>> here;

    for( const RUN& r : m_runs )
    {
        if( r.m_s0 - EPS <= aS && aS <= r.m_s1 + EPS )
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
    m_pitch = m_params.m_trackWidth + m_params.m_clearance + LANE_MARGIN;

    const double viaR = m_params.m_viaDiameter / 2.0;
    const double tw2 = m_params.m_trackWidth / 2.0;

    // A via in a lane: its neighbours step out until they keep the clearance to it, and two
    // vias side by side keep it to each other
    m_bubble = std::max( { 0.0, viaR + m_params.m_clearance + tw2 - m_pitch,
                           ( 2.0 * viaR + m_params.m_clearance - m_pitch ) / 2.0 } );
    m_bubbleFlat = viaR + m_params.m_clearance + tw2;
    m_bubbleRamp = std::max( 16.0 * m_bubble, 4e6 );

    // Neighbouring peels on one side are parallel curves: a little more than a pitch apart
    // along the spine keeps them a pitch apart.  A freed lane waits longer: the peel leaving it
    // and the one coming in must not meet
    if( m_params.m_eventGap <= 0.0 )
        m_params.m_eventGap = 1.5 * m_pitch;

    if( m_params.m_reuseGap <= 0.0 )
        m_params.m_reuseGap = 2.0 * ( m_params.m_viaDiameter + m_params.m_clearance );

    // The radius depends on the width, the width on the plan, the plan on the rounded spine:
    // round, plan, and round again when the river came out wider than the corners hold
    int radius = std::max( m_params.m_cornerRadius, 2 * m_pitch );

    for( int pass = 0; pass < 3; pass++ )
    {
        roundSpine( aSpine, radius );

        if( m_length <= 0.0 )
            return;

        build( aPads );

        if( !m_plan || !m_plan->IsValid() )
            return;

        // The widest the lanes stand from the spine anywhere (bubbles and openings in), and a
        // pitch inside the innermost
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

    for( int pass = 0; pass < 4 && W > 1; pass++ )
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
                const double need = m_pitch * std::sqrt( 1.0 + m * m );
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
        if( r.m_s0 <= aS && aS <= r.m_s1 )
        {
            lo = lo < 0 ? r.m_lane : std::min( lo, r.m_lane );
            hi = std::max( hi, r.m_lane );
        }
    }

    if( lo < 0 )
        return 0.0;

    return Offset( hi, aS ) - Offset( lo, aS ) + m_pitch;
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

            double       dq = 0.0;
            const double sq = Project( VECTOR2D( pad.m_pos ) + way * APPROACH, &dq );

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
        if( pn.m_contacts.empty() && sides.size() == 2 && sides[0].m_side != sides[1].m_side
            && std::abs( sides[1].m_sp - sides[0].m_sp ) < m_params.m_crossLength )
        {
            const double sc = std::clamp( ( sides[0].m_sp + sides[1].m_sp ) / 2.0,
                                          m_params.m_endRoom, m_length - m_params.m_endRoom );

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
            const double  lead = m_params.m_lead * std::abs( sc.m_d );

            sc.m_s = join ? sc.m_sp + lead : sc.m_sp - lead;
            sc.m_s = std::clamp( sc.m_s, m_params.m_endRoom, m_length - m_params.m_endRoom );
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
            if( sc.m_s > m_length - m_params.m_endRoom )
            {
                PROBLEM p;
                p.m_kind = "crowded";
                p.m_net = net;
                p.m_at = VECTOR2I( aPads[sc.m_pad].m_pos );
                p.m_words = "pushed past the end room by the events before it";
                m_problems.push_back( p );
                sc.m_s = m_length - m_params.m_endRoom;
            }
        }
    }

    BRAID_RIVER::PARAMS pp;
    pp.m_reuseGap = m_params.m_reuseGap;
    pp.m_extraLanes = m_params.m_extraLanes;
    pp.m_freeStartOrder = m_params.m_freeStartOrder;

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
        std::map<SIDE, double> lastSame = { { SIDE::LEFT, -1e18 }, { SIDE::RIGHT, -1e18 } };
        std::map<SIDE, double> lastSameDive = lastSame;

        for( SIDE_CONTACT* sc : all )
        {
            const bool dives = diving.count( sc->m_pad );
            double     lo = lastSame[sc->m_side] + m_params.m_eventGap;

            lo = std::max( lo, lastSameDive[sc->m_side] + divePitch );

            if( dives )
            {
                lo = std::max( lo, lastDive + divePitch );
                lo = std::max( lo, lastSame[sc->m_side] + divePitch );
            }

            if( sc->m_s < lo - 1.0 )
            {
                sc->m_s = std::min( lo, m_length - m_params.m_endRoom );
                moved = true;
            }

            lastSame[sc->m_side] = sc->m_s;

            if( dives )
            {
                lastDive = sc->m_s;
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

    const BRAID_RIVER&         plan = *m_plan;
    const std::vector<BRAID_RIVER::EVENT>& events = plan.Events();

    // Where each fan's back-layer nets meet their lanes: a via just inside each end
    const double fanViaS0 = m_bubbleFlat;
    const double fanViaS1 = m_length - m_bubbleFlat;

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
    const double tw2 = m_params.m_trackWidth / 2.0;

    auto fit =
            [&]( const std::vector<VECTOR2D>& aPts, const VECTOR2D& aIn,
                 const VECTOR2D& aOut ) -> SHAPE_LINE_CHAIN
            {
                SHAPE_LINE_CHAIN chords;

                for( const VECTOR2D& p : aPts )
                {
                    const VECTOR2I q( KiROUND( p.x ), KiROUND( p.y ) );

                    if( chords.PointCount() == 0 || chords.CLastPoint() != q )
                        chords.Append( q );
                }

                if( !m_params.m_arcs || chords.PointCount() < 3 )
                    return chords;

                return BRAID_ARCS::FromChords( chords, 3000.0, 0.0, 0.35, aIn, aOut );
            };

    auto track =
            [&]( NET_RESULT& aRes, const std::vector<VECTOR2D>& aPts, int aLayer,
                 const std::string& aWhat, const VECTOR2D& aIn = VECTOR2D(),
                 const VECTOR2D& aOut = VECTOR2D() )
            {
                if( aPts.size() < 2 )
                    return;

                PIECE p;
                p.m_kind = PIECE_KIND::TRACK;
                p.m_layer = aLayer;
                p.m_line = fit( aPts, aIn, aOut );
                p.m_what = aWhat;

                if( p.m_line.PointCount() >= 2 )
                    aRes.m_pieces.push_back( p );
            };

    std::vector<VECTOR2D> placedVias;

    auto via =
            [&]( NET_RESULT& aRes, const VECTOR2D& aAt, const std::string& aWhat )
            {
                PIECE p;
                p.m_kind = PIECE_KIND::VIA;
                p.m_pos = VECTOR2I( KiROUND( aAt.x ), KiROUND( aAt.y ) );
                placedVias.push_back( aAt );
                p.m_what = aWhat;
                aRes.m_pieces.push_back( p );
            };

    auto bezier =
            []( const VECTOR2D& a, const VECTOR2D& b, const VECTOR2D& c, const VECTOR2D& d )
            {
                // Dense in parameter, then thinned by length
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

    auto padExtent =
            []( const PAD& aPad )
            {
                return std::max( aPad.m_size.x, aPad.m_size.y ) / 2.0;
            };

    // The outermost lane in use on a side at aS, not aNet's; -1 when none
    auto outermost =
            [&]( double aS, bool aLeft, int aNet ) -> int
            {
                int best = -1;

                for( const BRAID_RIVER::RUN& r : plan.Runs() )
                {
                    if( r.m_net == aNet || r.m_s0 > aS || aS > r.m_s1 )
                        continue;

                    if( best < 0 || ( aLeft ? r.m_lane < best : r.m_lane > best ) )
                        best = r.m_lane;
                }

                return best;
            };

    std::map<int, NET_RESULT*> resultOf;

    for( NET_RESULT& r : m_nets )
        resultOf[r.m_net] = &r;

    for( const BRAID_RIVER::RUN& run : plan.Runs() )
    {
        NET_RESULT& res = *resultOf[run.m_net];

        double laneS0 = run.m_s0;
        double laneS1 = run.m_s1;

        // Cut the lane at every tap so the branch meets a vertex
        std::vector<double> cuts;

        for( int ei : run.m_events )
        {
            const BRAID_RIVER::EVENT& e = events[ei];

            if( e.m_side == SIDE::START && e.m_dives )
                laneS0 = fanViaS0;
            else if( e.m_side == SIDE::END && e.m_dives )
                laneS1 = fanViaS1;
            else if( e.m_kind == BRAID_RIVER::EVENT_KIND::TAP )
                cuts.push_back( e.m_s );
        }

        cuts.push_back( laneS0 );
        cuts.push_back( laneS1 );
        std::sort( cuts.begin(), cuts.end() );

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

            track( res, pts, 0, "lane", TangentAt( a ), TangentAt( b ) );
        }

        // ---- Each event's copper
        for( int ei : run.m_events )
        {
            const BRAID_RIVER::EVENT& e = events[ei];
            const PAD&                pad = aPads[e.m_contact];
            const VECTOR2D            P( pad.m_pos );

            if( e.m_side == SIDE::START || e.m_side == SIDE::END )
            {
                const bool     atEnd = e.m_side == SIDE::END;
                const double   s = atEnd ? ( e.m_dives ? fanViaS1 : m_length )
                                         : ( e.m_dives ? fanViaS0 : 0.0 );
                const VECTOR2D A = lanePoint( run.m_lane, s );
                const VECTOR2D t = TangentAt( s );
                const VECTOR2D away = atEnd ? t : -t;    // from the lane toward the pad
                // Handles along the spine only: every fan curve then has the same profile
                // along it, so curves in order across stay in order (nested), whatever their
                // reach across
                const double   h = std::max( 1e6, 0.5 * std::abs( ( P - A ).Dot( t ) ) );
                std::vector<VECTOR2D> pts = bezier( A, A + away * h, P - away * h, P );

                if( e.m_unresolved )
                {
                    PROBLEM p;
                    p.m_kind = "unresolved";
                    p.m_net = run.m_net;
                    p.m_at = pad.m_pos;
                    p.m_words = std::string( "crosses the " ) + ( atEnd ? "end" : "start" )
                                + " fan on both layers: left out there";
                    m_problems.push_back( p );
                    continue;
                }

                if( !e.m_dives )
                {
                    track( res, pts, 0, "fan", away, VECTOR2D() );
                    continue;
                }

                via( res, A, "fan via" );

                if( pad.m_eitherLayer )
                {
                    track( res, pts, 1, "fan", away, VECTOR2D() );
                    continue;
                }

                // Up again by the pad
                size_t q = pts.size() - 1;

                while( q > 0 && ( pts[q] - P ).EuclideanNorm() < padExtent( pad ) + viaR + clr )
                    q--;

                std::vector<VECTOR2D> back( pts.begin(), pts.begin() + q + 1 );
                std::vector<VECTOR2D> front( pts.begin() + q, pts.end() );
                track( res, back, 1, "fan", away, VECTOR2D() );
                via( res, pts[q], "fan via" );
                track( res, front, 0, "fan" );
                continue;
            }

            const bool     left = e.m_side == SIDE::LEFT;
            const bool     join = e.m_kind == BRAID_RIVER::EVENT_KIND::JOIN;
            const VECTOR2D A = lanePoint( run.m_lane, e.m_s );
            const VECTOR2D t = TangentAt( e.m_s );
            double         dPad = 0.0;
            const double   sp = Project( P, &dPad );
            const VECTOR2D b = departure( pad, e.m_side, sp );
            const VECTOR2D away = join ? -t : t;
            const double   dist = ( P - A ).EuclideanNorm();
            const double   h1 = m_params.m_peelHandle * dist;
            const double   h2 = std::min( m_params.m_peelHandle * dist,
                                          std::abs( ( P - A ).Dot( VECTOR2D( -t.y, t.x ) ) ) * 0.6 );
            std::vector<VECTOR2D> pts = bezier( A, A + away * h1, P + b * h2, P );
            const std::string     what = join ? "peel-in"
                                         : e.m_kind == BRAID_RIVER::EVENT_KIND::TAP ? "tap" : "peel-off";

            if( !e.m_dives )
            {
                track( res, pts, 0, what, away, VECTOR2D() );
                continue;
            }

            // A dive: straight across under the lanes outside it, a strip of the back layer at
            // its own s (the channel router's vertical layer), up by a via beyond the edge,
            // and from there a curve out to the pad
            const VECTOR2D n( -t.y, t.x );
            const VECTOR2D out = left ? -n : n;
            const int      o = outermost( e.m_s, left, run.m_net );
            const double   edge = o < 0 ? Offset( run.m_lane, e.m_s ) : Offset( o, e.m_s );
            const double   qOff = edge + ( left ? -1.0 : 1.0 ) * ( viaR + clr + tw2 + 30000.0 );
            const VECTOR2D Q = PointAt( e.m_s ) + n * qOff;
            const double   qDist = ( P - Q ).EuclideanNorm();
            const double   hq = m_params.m_peelHandle * qDist;
            const double   hp = std::min( hq, std::abs( ( P - Q ).Dot( n ) ) * 0.6 + 1e5 );
            std::vector<VECTOR2D> curve = bezier( Q, Q + out * hq, P + b * hp, P );

            if( qDist < padExtent( pad ) + viaR + clr )
            {
                PROBLEM p;
                p.m_kind = "dive room";
                p.m_net = run.m_net;
                p.m_at = pad.m_pos;
                p.m_words = "the pad is too close to the river's edge for the via up";
                m_problems.push_back( p );
            }

            via( res, A, "dive via" );
            track( res, { A, Q }, 1, what );

            if( pad.m_eitherLayer )
            {
                track( res, curve, 1, what, out, VECTOR2D() );
                continue;
            }

            via( res, Q, "dive via" );
            track( res, curve, 0, what, out, VECTOR2D() );
        }
    }

    // ---- Crossings: a strip straight under the river at their s, a via each side beyond
    // the outermost lane in use there, curves out to the pads
    for( const auto& [net, sides] : crossings )
    {
        NET_RESULT&    res = *resultOf[net];
        const double   sc = sides[0].m_s;
        const VECTOR2D t = TangentAt( sc );
        const VECTOR2D n( -t.y, t.x );
        const int      lo = outermost( sc, true, -1 );
        const double   margin = viaR + clr + tw2 + 30000.0;
        const double   offL = ( lo < 0 ? 0.0 : Offset( lo, sc ) ) - margin;
        const int      hi = outermost( sc, false, -1 );
        const double   offR = ( hi < 0 ? 0.0 : Offset( hi, sc ) ) + margin;

        std::vector<VECTOR2D> ends;

        for( const SIDE_CONTACT& c : sides )
        {
            const bool     left = c.m_side == SIDE::LEFT;
            const PAD&     pad = aPads[c.m_pad];
            const VECTOR2D P( pad.m_pos );
            const VECTOR2D Q = PointAt( sc ) + n * ( left ? offL : offR );
            const VECTOR2D out = left ? -n : n;
            double         dPad = 0.0;
            const double   sp = Project( P, &dPad );
            const VECTOR2D b = departure( pad, c.m_side, sp );
            const double   dist = ( P - Q ).EuclideanNorm();
            const double   hq = m_params.m_peelHandle * dist;
            const double   hp = std::min( hq, std::abs( ( P - Q ).Dot( n ) ) * 0.6 + 1e5 );

            ends.push_back( Q );

            if( pad.m_eitherLayer )
            {
                track( res, bezier( Q, Q + out * hq, P + b * hp, P ), 1, "crossing", out );
                continue;
            }

            via( res, Q, "crossing via" );
            track( res, bezier( Q, Q + out * hq, P + b * hp, P ), 0, "crossing", out );
        }

        track( res, ends, 1, "crossing" );
    }
}

} // namespace PNS
