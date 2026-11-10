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

#include "pns_braid_exits.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>

namespace PNS {

namespace
{

const double EPS = 1e-9;

double dot( const VECTOR2D& a, const VECTOR2D& b )
{
    return a.x * b.x + a.y * b.y;
}


double len( const VECTOR2D& a )
{
    return std::hypot( a.x, a.y );
}


VECTOR2D unit( const VECTOR2D& a )
{
    double l = len( a );

    if( l == 0.0 )
        l = 1.0;

    return VECTOR2D( a.x / l, a.y / l );
}


VECTOR2D lerp( const VECTOR2D& a, const VECTOR2D& b, double k )
{
    return VECTOR2D( a.x + ( b.x - a.x ) * k, a.y + ( b.y - a.y ) * k );
}

} // namespace


const char* BRAID_EXITS::SideName( SIDE aSide )
{
    switch( aSide )
    {
    case SIDE::LEFT:  return "left";
    case SIDE::END:   return "end";
    case SIDE::RIGHT: return "right";
    }

    return "?";
}


const char* BRAID_EXITS::ProblemName( PROBLEM_KIND aKind )
{
    switch( aKind )
    {
    case PROBLEM_KIND::INSIDE:   return "inside";
    case PROBLEM_KIND::LATE:     return "late";
    case PROBLEM_KIND::CROWDED:  return "crowded";
    case PROBLEM_KIND::PAST_END: return "past end";
    }

    return "?";
}


BRAID_EXITS::PARAMS BRAID_EXITS::PARAMS::ForPitch( double aPitch, double aPeelLength )
{
    PARAMS p;
    double k = aPitch / 11.0;

    p.m_exitMin *= k;
    p.m_endMargin *= k;
    p.m_endZone *= k;
    p.m_cluster *= k;
    p.m_exitMargin *= k;
    p.m_peelLength = aPeelLength;
    return p;
}


BRAID_EXITS::PARAMS BRAID_EXITS::PARAMS::Prototype()
{
    return PARAMS();
}


BRAID_EXITS::BRAID_EXITS( const SPINE& aSpine, const std::vector<NET>& aNets ) :
        BRAID_EXITS( aSpine, aNets, PARAMS::Prototype() )
{
}


BRAID_EXITS::BRAID_EXITS( const SPINE& aSpine, const std::vector<NET>& aNets,
                          const PARAMS& aParams ) :
        m_valid( false ),
        m_params( aParams ),
        m_points( aSpine.m_points ),
        m_arc( aSpine.m_arc ),
        m_tangents( aSpine.m_tangents ),
        m_length( 0.0 )
{
    int n = (int) m_points.size();

    if( n < 2 )
        return;

    if( (int) m_arc.size() != n )
    {
        m_arc.assign( 1, 0.0 );

        for( int i = 1; i < n; i++ )
            m_arc.push_back( m_arc.back() + len( m_points[i] - m_points[i - 1] ) );
    }

    for( int i = 1; i < n; i++ )
    {
        if( m_arc[i] < m_arc[i - 1] )
            return;
    }

    if( (int) m_tangents.size() != n )
    {
        m_tangents.clear();

        for( int i = 0; i < n; i++ )
            m_tangents.push_back( unit( m_points[std::min( i + 1, n - 1 )]
                                        - m_points[std::max( i - 1, 0 )] ) );
    }

    m_length = m_arc.back();

    if( m_length <= 0.0 )
        return;

    std::set<int> seen;

    for( const NET& net : aNets )
    {
        if( !seen.insert( net.m_net ).second )
            return;

        m_start.push_back( net.m_net );
    }

    // Everything by net number, so ties break by net as the prototype's do
    m_nets = aNets;

    std::sort( m_nets.begin(), m_nets.end(),
               []( const NET& a, const NET& b )
               {
                   return a.m_net < b.m_net;
               } );

    for( int i = 0; i < (int) m_nets.size(); i++ )
        m_index[m_nets[i].m_net] = i;

    m_valid = true;

    preferredExits();

    // Left exits outermost first, then the nets riding to the end swept by angle around it,
    // then right exits.
    FRAME end = At( m_length );

    auto angle =
            [&]( int aNet )
            {
                VECTOR2D d = m_nets[index( aNet )].m_dest - end.m_p;
                return std::atan2( dot( d, end.m_n ), dot( d, end.m_t ) );
            };

    std::vector<int> ends;

    for( const EXIT& e : m_pref )
    {
        if( e.m_side == SIDE::END )
            ends.push_back( e.m_net );
    }

    std::stable_sort( ends.begin(), ends.end(),
                      [&]( int a, int b )
                      {
                          return angle( a ) < angle( b );
                      } );

    m_target = SideOrder( SIDE::LEFT );
    m_target.insert( m_target.end(), ends.begin(), ends.end() );

    std::vector<int> right = SideOrder( SIDE::RIGHT );
    m_target.insert( m_target.end(), right.rbegin(), right.rend() );

    m_early = Place( {} );

    for( const EXIT& e : m_early )
        m_due[e.m_net] = e.m_s;

    m_stretches = BuildStretches( m_length, { m_target }, {}, m_early );
    m_problems = CheckCrowded( m_early, m_params.m_peelLength );

    for( PROBLEM& p : CheckOutside( m_stretches, m_early ) )
        m_problems.push_back( std::move( p ) );
}


int BRAID_EXITS::index( int aNet ) const
{
    auto it = m_index.find( aNet );
    return it == m_index.end() ? -1 : it->second;
}


const BRAID_EXITS::NET* BRAID_EXITS::Net( int aNet ) const
{
    int i = index( aNet );
    return i < 0 ? nullptr : &m_nets[i];
}


const BRAID_EXITS::EXIT* BRAID_EXITS::PreferredExit( int aNet ) const
{
    int i = index( aNet );
    return i < 0 || i >= (int) m_pref.size() ? nullptr : &m_pref[i];
}


BRAID_EXITS::FRAME BRAID_EXITS::At( double aS ) const
{
    int    last = (int) m_points.size() - 1;
    int    i = 0;
    double k = 0.0;

    if( aS >= m_arc[last] )
    {
        i = last - 1;
        k = 1.0;
    }
    else if( aS > m_arc[0] )
    {
        i = (int) ( std::upper_bound( m_arc.begin(), m_arc.end(), aS ) - m_arc.begin() ) - 1;
        i = std::min( std::max( i, 0 ), last - 1 );

        double seg = m_arc[i + 1] - m_arc[i];
        k = seg > 0.0 ? std::min( 1.0, std::max( 0.0, ( aS - m_arc[i] ) / seg ) ) : 0.0;
    }

    FRAME f;
    f.m_p = lerp( m_points[i], m_points[i + 1], k );
    f.m_t = unit( lerp( m_tangents[i], m_tangents[i + 1], k ) );
    f.m_n = VECTOR2D( f.m_t.y, -f.m_t.x );
    return f;
}


void BRAID_EXITS::preferredExits()
{
    const PARAMS& p = m_params;
    FRAME         end = At( m_length );

    for( const NET& net : m_nets )
    {
        int    best = 0;
        double bestD = std::numeric_limits<double>::infinity();

        for( int k = 0; k < (int) m_points.size(); k++ )
        {
            double d = len( net.m_dest - m_points[k] );

            if( d < bestD )
            {
                bestD = d;
                best = k;
            }
        }

        EXIT e;
        e.m_net = net.m_net;
        e.m_close = m_arc[best];
        e.m_dist = bestD;

        if( e.m_close >= m_length - p.m_endZone )
        {
            VECTOR2D d = net.m_dest - end.m_p;
            double   ahead = dot( d, end.m_t );
            double   across = dot( d, end.m_n );

            if( ahead > std::abs( across ) * p.m_aheadRatio )
            {
                e.m_side = SIDE::END;
                e.m_pref = m_length;
            }
            else
            {
                e.m_side = across < 0.0 ? SIDE::LEFT : SIDE::RIGHT;
                e.m_pref = std::min( m_length - p.m_endMargin,
                                     std::max( p.m_exitMin, m_length - p.m_endLead * len( d ) ) );
            }
        }
        else
        {
            FRAME at = At( e.m_close );
            e.m_side = dot( net.m_dest - at.m_p, at.m_n ) < 0.0 ? SIDE::LEFT : SIDE::RIGHT;
            e.m_pref = std::min( m_length - p.m_endMargin,
                                 std::max( p.m_exitMin, e.m_close - p.m_lead * bestD ) );
        }

        // The caller's side, when given: END rides to the end; a side forced on a net whose
        // pad lies ahead of the end peels just before it
        if( net.m_side && *net.m_side != e.m_side )
        {
            if( *net.m_side == SIDE::END )
            {
                e.m_pref = m_length;
            }
            else if( e.m_side == SIDE::END )
            {
                e.m_pref = std::min( m_length - p.m_endMargin,
                                     std::max( p.m_exitMin,
                                               m_length - p.m_endLead * len( net.m_dest - end.m_p ) ) );
            }

            e.m_side = *net.m_side;
        }

        e.m_s = e.m_pref;
        m_pref.push_back( e );
    }

    rank( m_pref );
}


void BRAID_EXITS::rank( std::vector<EXIT>& aExits ) const
{
    // Exits far apart along the bundle go in bundle order; exits close together are swept
    // by angle around their shared exit point, most backward-and-outward first.
    for( SIDE side : { SIDE::LEFT, SIDE::RIGHT } )
    {
        std::vector<EXIT*> group;

        for( EXIT& e : aExits )
        {
            if( e.m_side == side )
                group.push_back( &e );
        }

        std::sort( group.begin(), group.end(),
                   []( const EXIT* a, const EXIT* b )
                   {
                       if( a->m_pref != b->m_pref )
                           return a->m_pref < b->m_pref;

                       return a->m_net < b->m_net;
                   } );

        std::vector<EXIT*> order;
        size_t             i = 0;

        while( i < group.size() )
        {
            size_t j = i + 1;

            while( j < group.size()
                   && group[j]->m_pref - group[j - 1]->m_pref < m_params.m_cluster )
            {
                j++;
            }

            double mid = 0.0;

            for( size_t c = i; c < j; c++ )
                mid += group[c]->m_pref;

            mid /= double( j - i );

            FRAME    at = At( mid );
            VECTOR2D outward = at.m_n * double( static_cast<int>( side ) );
            std::map<int, double> sweep;

            for( size_t c = i; c < j; c++ )
            {
                VECTOR2D d = m_nets[index( group[c]->m_net )].m_dest - at.m_p;
                sweep[group[c]->m_net] = std::atan2( dot( d, outward ), dot( d, at.m_t ) );
            }

            std::vector<EXIT*> cluster( group.begin() + i, group.begin() + j );

            std::sort( cluster.begin(), cluster.end(),
                       [&]( const EXIT* a, const EXIT* b )
                       {
                           double sa = sweep[a->m_net];
                           double sb = sweep[b->m_net];

                           if( sa != sb )
                               return sa > sb;

                           return a->m_net < b->m_net;
                       } );

            order.insert( order.end(), cluster.begin(), cluster.end() );
            i = j;
        }

        for( int r = 0; r < (int) order.size(); r++ )
            order[r]->m_rank = r;
    }
}


std::vector<int> BRAID_EXITS::SideOrder( SIDE aSide ) const
{
    std::vector<const EXIT*> side;

    for( const EXIT& e : m_pref )
    {
        if( e.m_side == aSide )
            side.push_back( &e );
    }

    std::stable_sort( side.begin(), side.end(),
                      []( const EXIT* a, const EXIT* b )
                      {
                          return a->m_rank < b->m_rank;
                      } );

    std::vector<int> out;

    for( const EXIT* e : side )
        out.push_back( e->m_net );

    return out;
}


double BRAID_EXITS::WantedPos( const EXIT& aExit, double aNeed ) const
{
    if( aExit.m_side == SIDE::END )
        return m_length;

    // A net that cannot leave before its pad goes past it and comes back
    if( aNeed > aExit.m_close )
    {
        return std::min( m_length - m_params.m_endMargin,
                         std::max( aNeed, aExit.m_close + m_params.m_lead * aExit.m_dist ) );
    }

    return aExit.m_pref;
}


std::vector<BRAID_EXITS::EXIT> BRAID_EXITS::Place( const std::map<int, double>& aNeed ) const
{
    std::vector<EXIT> out = m_pref;
    const PARAMS&     p = m_params;

    auto need =
            [&]( int aNet )
            {
                auto it = aNeed.find( aNet );
                return it == aNeed.end() ? 0.0 : it->second;
            };

    for( SIDE side : { SIDE::LEFT, SIDE::RIGHT } )
    {
        double prev = -std::numeric_limits<double>::infinity();

        for( int net : SideOrder( side ) )
        {
            EXIT&  e = out[index( net )];
            double runway = p.m_pushForRunway ? need( net ) : 0.0;
            double wanted = WantedPos( e, runway ) + m_nets[index( net )].m_peel;

            e.m_s = std::min( m_length - p.m_endMargin,
                              std::max( { p.m_exitMin, wanted, runway, prev + p.m_peelLength } ) );
            prev = e.m_s;
        }
    }

    return out;
}


std::vector<BRAID_EXITS::STRETCH>
BRAID_EXITS::BuildStretches( double aLength, const std::vector<std::vector<int>>& aOrders,
                             const std::vector<WINDOW>& aWindows, const std::vector<EXIT>& aExits )
{
    std::vector<STRETCH> out;

    if( aOrders.empty() || aLength <= 0.0 )
        return out;

    std::vector<double> breaks = { 0.0, aLength };

    auto inside =
            [&]( double s )
            {
                return s > EPS && s < aLength - EPS;
            };

    for( const WINDOW& w : aWindows )
    {
        for( double s : { w.m_s0, w.m_s1 } )
        {
            if( inside( s ) )
                breaks.push_back( s );
        }
    }

    std::map<int, const EXIT*> exitOf;

    for( const EXIT& e : aExits )
    {
        exitOf[e.m_net] = &e;

        if( e.m_side != SIDE::END && inside( e.m_s ) )
            breaks.push_back( e.m_s );
    }

    std::sort( breaks.begin(), breaks.end() );

    auto present =
            [&]( int aNet, double aMid )
            {
                auto it = exitOf.find( aNet );
                return it == exitOf.end() || it->second->m_side == SIDE::END
                       || it->second->m_s > aMid;
            };

    auto filtered =
            [&]( const std::vector<int>& aOrder, double aMid )
            {
                std::vector<int> nets;

                for( int net : aOrder )
                {
                    if( present( net, aMid ) )
                        nets.push_back( net );
                }

                return nets;
            };

    for( size_t i = 0; i + 1 < breaks.size(); i++ )
    {
        double a = breaks[i];
        double b = breaks[i + 1];

        if( b - a <= EPS )
            continue;

        double  mid = 0.5 * ( a + b );
        STRETCH st;
        st.m_s0 = a;
        st.m_s1 = b;

        int done = 0;

        for( int k = 0; k < (int) aWindows.size(); k++ )
        {
            if( mid >= aWindows[k].m_s0 && mid < aWindows[k].m_s1 && st.m_stage < 0 )
                st.m_stage = k;

            if( aWindows[k].m_s1 <= mid )
                done = k + 1;
        }

        int last = (int) aOrders.size() - 1;

        if( st.m_stage >= 0 )
        {
            st.m_from = filtered( aOrders[std::min( st.m_stage, last )], mid );
            st.m_to = filtered( aOrders[std::min( st.m_stage + 1, last )], mid );
        }
        else
        {
            st.m_from = filtered( aOrders[std::min( done, last )], mid );
            st.m_to = st.m_from;
        }

        out.push_back( std::move( st ) );
    }

    return out;
}


const BRAID_EXITS::STRETCH* BRAID_EXITS::StretchAt( const std::vector<STRETCH>& aStretches,
                                                     double aS )
{
    for( size_t i = 0; i < aStretches.size(); i++ )
    {
        const STRETCH& st = aStretches[i];

        if( aS >= st.m_s0 && ( aS < st.m_s1 || i + 1 == aStretches.size() ) )
            return aS <= st.m_s1 ? &st : nullptr;
    }

    return nullptr;
}


std::vector<BRAID_EXITS::PROBLEM>
BRAID_EXITS::CheckOutside( const std::vector<STRETCH>& aStretches, const std::vector<EXIT>& aExits )
{
    std::vector<PROBLEM> out;

    if( aStretches.empty() )
        return out;

    for( const EXIT& e : aExits )
    {
        if( e.m_side == SIDE::END )
            continue;

        // The stretch just before it leaves
        const STRETCH* before = &aStretches.front();

        for( const STRETCH& st : aStretches )
        {
            if( st.m_s0 < e.m_s - EPS )
                before = &st;
        }

        // Nets leaving at the same place ahead of it: the other side's, and its own side's
        // that rank before it
        std::set<int> gone;

        for( const EXIT& o : aExits )
        {
            if( o.m_net == e.m_net || o.m_side == SIDE::END || std::abs( o.m_s - e.m_s ) > EPS )
                continue;

            if( o.m_side != e.m_side || o.m_rank < e.m_rank )
                gone.insert( o.m_net );
        }

        std::vector<int> outside;

        for( const std::vector<int>* order : { &before->m_from, &before->m_to } )
        {
            std::vector<int> nets;

            for( int net : *order )
            {
                if( !gone.count( net ) )
                    nets.push_back( net );
            }

            auto it = std::find( nets.begin(), nets.end(), e.m_net );

            if( it == nets.end() )
                continue;

            std::vector<int> beyond;

            if( e.m_side == SIDE::LEFT )
                beyond.assign( nets.begin(), it );
            else
                beyond.assign( it + 1, nets.end() );

            for( int net : beyond )
            {
                if( std::find( outside.begin(), outside.end(), net ) == outside.end() )
                    outside.push_back( net );
            }
        }

        if( !outside.empty() )
        {
            PROBLEM p;
            p.m_kind = PROBLEM_KIND::INSIDE;
            p.m_net = e.m_net;
            p.m_s = e.m_s;
            p.m_outside = std::move( outside );
            out.push_back( std::move( p ) );
        }
    }

    return out;
}


std::vector<BRAID_EXITS::PROBLEM> BRAID_EXITS::CheckCrowded( const std::vector<EXIT>& aExits,
                                                            double aGap )
{
    std::vector<PROBLEM> out;

    for( SIDE side : { SIDE::LEFT, SIDE::RIGHT } )
    {
        std::vector<const EXIT*> order;

        for( const EXIT& e : aExits )
        {
            if( e.m_side == side )
                order.push_back( &e );
        }

        std::stable_sort( order.begin(), order.end(),
                          []( const EXIT* a, const EXIT* b )
                          {
                              return a->m_rank < b->m_rank;
                          } );

        for( size_t i = 1; i < order.size(); i++ )
        {
            double gap = order[i]->m_s - order[i - 1]->m_s;

            if( gap < aGap - 1e-6 )
            {
                PROBLEM p;
                p.m_kind = PROBLEM_KIND::CROWDED;
                p.m_net = order[i]->m_net;
                p.m_s = order[i]->m_s;
                p.m_by = aGap - gap;
                out.push_back( std::move( p ) );
            }
        }
    }

    return out;
}

} // namespace PNS
