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

#include <qa_utils/wx_utils/unit_test_utils.h>

#include <router/pns_braid_river.h>

#include <vector>


/**
 * The braid river's topology (PNS::BRAID_RIVER) on small tables: contacts in (where each
 * net's pads meet the spine, on which side), lanes, dives and width out.
 */
namespace
{

using RIVER = PNS::BRAID_RIVER;
using SIDE = RIVER::SIDE;

RIVER::CONTACT side( SIDE aSide, double aS, bool aEither = false )
{
    RIVER::CONTACT c;
    c.m_side = aSide;
    c.m_s = aS;
    c.m_eitherLayer = aEither;
    return c;
}

RIVER::CONTACT end( SIDE aSide, double aAcross )
{
    RIVER::CONTACT c;
    c.m_side = aSide;
    c.m_across = aAcross;
    c.m_eitherLayer = true;    // connectors at the ends: through-hole
    return c;
}

RIVER::NET net( int aNet, std::vector<RIVER::CONTACT> aContacts )
{
    RIVER::NET n;
    n.m_net = aNet;
    n.m_contacts = aContacts;
    return n;
}

int laneOf( const RIVER& aRiver, int aNet )
{
    const RIVER::RUN* r = aRiver.RunOf( aNet );
    return r ? r->m_lane : -1;
}

} // namespace


BOOST_AUTO_TEST_SUITE( PnsBraidRiver )


BOOST_AUTO_TEST_CASE( ThroughNetsInOrder )
{
    // Two nets straight through, in the same order at both ends: two lanes, nothing to cross
    RIVER r( { net( 1, { end( SIDE::START, -1 ), end( SIDE::END, -1 ) } ),
               net( 2, { end( SIDE::START, 1 ), end( SIDE::END, 1 ) } ) },
             100, {} );

    BOOST_REQUIRE( r.IsValid() );
    BOOST_CHECK_EQUAL( r.Width(), 2 );
    BOOST_CHECK_EQUAL( r.Density(), 2 );
    BOOST_CHECK_EQUAL( r.ViaCount(), 0 );
    BOOST_CHECK_LT( laneOf( r, 1 ), laneOf( r, 2 ) );
}


BOOST_AUTO_TEST_CASE( ThroughNetsSwapped )
{
    // The order flips: one of them fans on the back layer at one end, a via at its lane (the
    // pads are through-hole: no second via)
    RIVER r( { net( 1, { end( SIDE::START, -1 ), end( SIDE::END, 1 ) } ),
               net( 2, { end( SIDE::START, 1 ), end( SIDE::END, -1 ) } ) },
             100, {} );

    BOOST_CHECK_EQUAL( r.Width(), 2 );
    BOOST_CHECK_EQUAL( r.ViaCount(), 1 );
    BOOST_CHECK_EQUAL( r.DiveCount(), 1 );
    BOOST_CHECK_EQUAL( r.UnresolvedCount(), 0 );
}


BOOST_AUTO_TEST_CASE( LaneReuse )
{
    // One after the other on the left: one lane serves both
    RIVER::PARAMS p;
    p.m_reuseGap = 3;

    RIVER r( { net( 1, { side( SIDE::LEFT, 10 ), side( SIDE::LEFT, 20 ) } ),
               net( 2, { side( SIDE::LEFT, 30 ), side( SIDE::LEFT, 40 ) } ) },
             100, p );

    BOOST_CHECK_EQUAL( r.Width(), 1 );
    BOOST_CHECK_EQUAL( r.ViaCount(), 0 );
    BOOST_CHECK_EQUAL( laneOf( r, 1 ), laneOf( r, 2 ) );

    // Too close for the gap: two lanes
    RIVER q( { net( 1, { side( SIDE::LEFT, 10 ), side( SIDE::LEFT, 20 ) } ),
               net( 2, { side( SIDE::LEFT, 22 ), side( SIDE::LEFT, 40 ) } ) },
             100, p );

    BOOST_CHECK_EQUAL( q.Density(), 1 );
    BOOST_CHECK_EQUAL( q.Width(), 2 );
}


BOOST_AUTO_TEST_CASE( NestedOnOneSide )
{
    // B joins after A and leaves before it, both on the left: B must ride outside A.  The
    // greedy colouring puts A outside first; only a swap finds the plan with no dive.
    RIVER r( { net( 1, { side( SIDE::LEFT, 10 ), side( SIDE::LEFT, 50 ) } ),
               net( 2, { side( SIDE::LEFT, 20 ), side( SIDE::LEFT, 40 ) } ) },
             100, {} );

    BOOST_CHECK_EQUAL( r.Width(), 2 );
    BOOST_CHECK_EQUAL( r.ViaCount(), 0 );
    BOOST_CHECK_LT( laneOf( r, 2 ), laneOf( r, 1 ) );
    BOOST_CHECK_GT( r.GreedyVias(), 0 );
}


BOOST_AUTO_TEST_CASE( SidesSorted )
{
    // From the start, one leaves left, one right, one rides to the end: lanes left, middle,
    // right when the start's order allows it
    RIVER r( { net( 1, { end( SIDE::START, -2 ), side( SIDE::LEFT, 50 ) } ),
               net( 2, { end( SIDE::START, 0 ), end( SIDE::END, 0 ) } ),
               net( 3, { end( SIDE::START, 2 ), side( SIDE::RIGHT, 40 ) } ) },
             100, {} );

    BOOST_CHECK_EQUAL( r.ViaCount(), 0 );
    BOOST_CHECK_LT( laneOf( r, 1 ), laneOf( r, 2 ) );
    BOOST_CHECK_LT( laneOf( r, 2 ), laneOf( r, 3 ) );

    // The start in the other order: every lane choice crosses somewhere.  Best is one net
    // fanning on the back layer at the start (one via, a through-hole pad) and one dive at a
    // side (two): three, against four for keeping the start's order
    RIVER q( { net( 1, { end( SIDE::START, 2 ), side( SIDE::LEFT, 50 ) } ),
               net( 2, { end( SIDE::START, 0 ), end( SIDE::END, 0 ) } ),
               net( 3, { end( SIDE::START, -2 ), side( SIDE::RIGHT, 40 ) } ) },
             100, {} );

    BOOST_CHECK_EQUAL( q.UnresolvedCount(), 0 );
    BOOST_CHECK_EQUAL( q.ViaCount(), 3 );
    BOOST_CHECK_EQUAL( q.BackFan( false ).size(), 1u );
}


BOOST_AUTO_TEST_CASE( StartOrderKept )
{
    // The same, with the start's order kept: the sides pay instead
    RIVER::PARAMS p;
    p.m_freeStartOrder = false;

    RIVER q( { net( 1, { end( SIDE::START, 2 ), side( SIDE::LEFT, 50 ) } ),
               net( 2, { end( SIDE::START, 0 ), end( SIDE::END, 0 ) } ),
               net( 3, { end( SIDE::START, -2 ), side( SIDE::RIGHT, 40 ) } ) },
             100, p );

    BOOST_CHECK_EQUAL( q.UnresolvedCount(), 0 );
    BOOST_CHECK( q.BackFan( false ).empty() );
    BOOST_CHECK_GT( laneOf( q, 1 ), laneOf( q, 2 ) );
    BOOST_CHECK_GT( laneOf( q, 2 ), laneOf( q, 3 ) );
    BOOST_CHECK_EQUAL( q.ViaCount(), 4 );
}


BOOST_AUTO_TEST_CASE( CrossingTheRiver )
{
    // Three nets through; a fourth comes in from the left and leaves right at once: it crosses
    // all three at one end whatever its lane.  Two vias, the river four wide there.
    RIVER r( { net( 1, { end( SIDE::START, -1 ), end( SIDE::END, -1 ) } ),
               net( 2, { end( SIDE::START, 0 ), end( SIDE::END, 0 ) } ),
               net( 3, { end( SIDE::START, 1 ), end( SIDE::END, 1 ) } ),
               net( 4, { side( SIDE::LEFT, 40 ), side( SIDE::RIGHT, 45 ) } ) },
             100, {} );

    BOOST_CHECK_EQUAL( r.Density(), 4 );
    BOOST_CHECK_EQUAL( r.Width(), 4 );
    BOOST_CHECK_EQUAL( r.ViaCount(), 2 );
    BOOST_CHECK_EQUAL( r.DiveCount(), 1 );

    int dives = 0;

    for( const RIVER::EVENT& e : r.Events() )
    {
        if( e.m_dives )
        {
            dives++;
            BOOST_CHECK_EQUAL( e.m_net, 4 );
            BOOST_CHECK_EQUAL( e.m_crossed.size(), 3u );
        }
    }

    BOOST_CHECK_EQUAL( dives, 1 );
}


BOOST_AUTO_TEST_CASE( Taps )
{
    // A three-pad net: from the start, a tap on the right, leaving on the left.  A net through
    // beside it is in the way of one of the two, whichever side it rides: one dive.
    RIVER r( { net( 1, { end( SIDE::START, -1 ), side( SIDE::RIGHT, 30 ),
                         side( SIDE::LEFT, 60 ) } ),
               net( 2, { end( SIDE::START, 1 ), end( SIDE::END, 0 ) } ) },
             100, {} );

    BOOST_REQUIRE( r.RunOf( 1 ) );
    BOOST_CHECK_EQUAL( r.RunOf( 1 )->m_events.size(), 3u );
    BOOST_CHECK_EQUAL( r.DiveCount(), 1 );
    BOOST_CHECK_EQUAL( r.ViaCount(), 2 );

    int taps = 0;

    for( const RIVER::EVENT& e : r.Events() )
        taps += e.m_kind == RIVER::EVENT_KIND::TAP;

    BOOST_CHECK_EQUAL( taps, 1 );

    // Alone, nothing in its way
    RIVER q( { net( 1, { end( SIDE::START, -1 ), side( SIDE::RIGHT, 30 ),
                         side( SIDE::LEFT, 60 ) } ) },
             100, {} );

    BOOST_CHECK_EQUAL( q.ViaCount(), 0 );
}


BOOST_AUTO_TEST_CASE( WidthIsDensity )
{
    // A busy table with no side conflicts: left nets one after another, right nets the same,
    // overlapping the left ones, a few through.  The width is the density, no vias.
    std::vector<RIVER::NET> nets;
    int                     id = 1;

    for( int k = 0; k < 6; k++ )
    {
        nets.push_back( net( id++, { side( SIDE::LEFT, 5 + 20 * k ), side( SIDE::LEFT, 20 + 20 * k ) } ) );
        nets.push_back( net( id++, { side( SIDE::RIGHT, 12 + 18 * k ), side( SIDE::RIGHT, 27 + 18 * k ) } ) );
    }

    for( int k = 0; k < 3; k++ )
        nets.push_back( net( id++, { end( SIDE::START, k ), end( SIDE::END, k ) } ) );

    RIVER r( nets, 120, {} );

    BOOST_CHECK_EQUAL( r.Width(), r.Density() );
    BOOST_CHECK_EQUAL( r.ViaCount(), 0 );
    BOOST_CHECK_EQUAL( r.UnresolvedCount(), 0 );

    // Lanes never shared by nets in the river at once
    for( const RIVER::RUN& a : r.Runs() )
    {
        for( const RIVER::RUN& b : r.Runs() )
        {
            if( a.m_net < b.m_net && a.m_lane == b.m_lane )
                BOOST_CHECK( a.m_s1 < b.m_s0 || b.m_s1 < a.m_s0 );
        }
    }

    // The sections agree with the density
    int most = 0;

    for( const RIVER::SECTION& s : r.Sections() )
        most = std::max( most, s.m_count );

    BOOST_CHECK_EQUAL( most, r.Density() );
}


BOOST_AUTO_TEST_CASE( Dropped )
{
    RIVER r( { net( 1, { side( SIDE::LEFT, 10 ) } ),
               net( 2, { side( SIDE::LEFT, 10 ), side( SIDE::RIGHT, 30 ) } ) },
             100, {} );

    BOOST_CHECK_EQUAL( r.Dropped().size(), 1u );
    BOOST_CHECK_EQUAL( r.Runs().size(), 1u );

    RIVER none( {}, 100, {} );
    BOOST_CHECK( !none.IsValid() );
}


BOOST_AUTO_TEST_CASE( BuildStraight )
{
    // The geometry on an empty straight spine: three nets from a start row, one leaving to a
    // pad above (left of the direction of travel), one to a pad below, one to the end
    using BUILD = PNS::BRAID_RIVER_BUILD;

    std::vector<BUILD::PAD> pads;

    auto pad = [&]( int aNet, double x, double y, bool aStart, bool aEnd )
    {
        BUILD::PAD p;
        p.m_id = (int) pads.size();
        p.m_net = aNet;
        p.m_pos = VECTOR2I( x * 1e6, y * 1e6 );
        p.m_size = VECTOR2I( 1e6, 1e6 );
        p.m_eitherLayer = aStart || aEnd;
        p.m_atStart = aStart;
        p.m_atEnd = aEnd;
        pads.push_back( p );
    };

    pad( 1, 0, -2, true, false );
    pad( 2, 0, 0, true, false );
    pad( 3, 0, 2, true, false );
    pad( 1, 40, -8, false, false );
    pad( 3, 50, 8, false, false );
    pad( 2, 80, 0, false, true );

    BUILD b( { VECTOR2I( 5e6, 0 ), VECTOR2I( 75e6, 0 ) }, pads, BUILD::PARAMS() );

    BOOST_REQUIRE( b.IsValid() );
    BOOST_CHECK_EQUAL( b.Plan()->Width(), 3 );
    BOOST_CHECK_EQUAL( b.ViaCount(), 0 );
    BOOST_CHECK_CLOSE( b.Length(), 70e6, 1e-3 );

    for( const BUILD::NET_RESULT& r : b.Nets() )
    {
        BOOST_CHECK_MESSAGE( r.m_status == "river", r.m_status + ": " + r.m_why );
        BOOST_CHECK_GE( r.m_pieces.size(), 2u );

        // Pieces meet end to end from pad to pad
        BOOST_CHECK( r.m_pieces.front().m_kind == BUILD::PIECE_KIND::TRACK );
    }

    // Net 1 leaves on the left (y < 0 on screen is the left of travelling +x)
    const PNS::BRAID_RIVER::RUN* run = b.Plan()->RunOf( 1 );
    BOOST_REQUIRE( run );
    BOOST_CHECK_EQUAL( run->m_lane, 0 );

    // A net from a pad above to a pad below, near each other along the river: a crossing,
    // no lane, two vias and a strip under the river on the back layer
    pad( 4, 30, -8, false, false );
    pad( 4, 33, 8, false, false );

    BUILD c( { VECTOR2I( 5e6, 0 ), VECTOR2I( 75e6, 0 ) }, pads, BUILD::PARAMS() );

    BOOST_REQUIRE( c.IsValid() );
    BOOST_CHECK( !c.Plan()->RunOf( 4 ) );
    BOOST_CHECK_EQUAL( c.Plan()->Width(), 3 );
    BOOST_CHECK_EQUAL( c.ViaCount(), 2 );

    for( const BUILD::NET_RESULT& r : c.Nets() )
    {
        if( r.m_net != 4 )
            continue;

        BOOST_CHECK_MESSAGE( r.m_status == "crossing", r.m_status + ": " + r.m_why );
        int back = 0;

        for( const BUILD::PIECE& p : r.m_pieces )
            back += p.m_kind == BUILD::PIECE_KIND::TRACK && p.m_layer == 1;

        BOOST_CHECK_EQUAL( back, 1 );
    }
}


BOOST_AUTO_TEST_CASE( BuildHonest )
{
    // The board's probes: what they block is never drawn.  A wall on the front layer across
    // the way of the peel-off to the pad below sends it to the back layer (a via out of the
    // river, a via beside the pad); a wall on both layers leaves the net out, with the reason
    using BUILD = PNS::BRAID_RIVER_BUILD;

    std::vector<BUILD::PAD> pads;

    auto pad = [&]( int aNet, double x, double y, bool aStart, bool aEnd )
    {
        BUILD::PAD p;
        p.m_id = (int) pads.size();
        p.m_net = aNet;
        p.m_pos = VECTOR2I( x * 1e6, y * 1e6 );
        p.m_size = VECTOR2I( 1e6, 1e6 );
        p.m_eitherLayer = aStart || aEnd;
        p.m_atStart = aStart;
        p.m_atEnd = aEnd;
        p.m_name = "P" + std::to_string( p.m_id );
        pads.push_back( p );
    };

    pad( 1, 0, -2, true, false );
    pad( 2, 0, 0, true, false );
    pad( 3, 0, 2, true, false );
    pad( 1, 40, -8, false, false );
    pad( 3, 50, 8, false, false );
    pad( 2, 80, 0, false, true );

    auto wall = [&]( bool aBoth )
    {
        BUILD::PARAMS params;
        params.m_trackBlocked = [aBoth]( const SEG& aSeg, int aLayer, int aNet, std::string* aWhat )
        {
            // A band 3.5 .. 5.5 mm below the spine, from x 30 to 60 mm
            auto in = []( const VECTOR2I& p )
            {
                return p.x > 30e6 && p.x < 60e6 && p.y > 3.5e6 && p.y < 5.5e6;
            };

            const bool hit = ( aLayer == 0 || aBoth ) && ( in( aSeg.A ) || in( aSeg.B ) );

            if( hit && aWhat )
                *aWhat = "a test wall";

            return hit;
        };

        return params;
    };

    BUILD front( { VECTOR2I( 5e6, 0 ), VECTOR2I( 75e6, 0 ) }, pads, wall( false ) );
    BOOST_REQUIRE( front.IsValid() );

    for( const BUILD::NET_RESULT& r : front.Nets() )
    {
        BOOST_CHECK_MESSAGE( r.m_status == "river", r.m_status + ": " + r.m_why );

        if( r.m_net != 3 )
            continue;

        int back = 0, vias = 0;

        for( const BUILD::PIECE& p : r.m_pieces )
        {
            back += p.m_kind == BUILD::PIECE_KIND::TRACK && p.m_layer == 1;
            vias += p.m_kind == BUILD::PIECE_KIND::VIA;
        }

        BOOST_CHECK_GE( back, 1 );
        BOOST_CHECK_EQUAL( vias, 2 );
    }

    BUILD both( { VECTOR2I( 5e6, 0 ), VECTOR2I( 75e6, 0 ) }, pads, wall( true ) );
    BOOST_REQUIRE( both.IsValid() );

    for( const BUILD::NET_RESULT& r : both.Nets() )
    {
        if( r.m_net == 3 )
        {
            BOOST_CHECK_EQUAL( r.m_status, "left out" );
            BOOST_CHECK_MESSAGE( r.m_why.find( "a test wall" ) != std::string::npos, r.m_why );
            BOOST_CHECK( r.m_pieces.empty() );
        }
        else
        {
            BOOST_CHECK_MESSAGE( r.m_status == "river", r.m_status + ": " + r.m_why );
        }
    }

    // Net 3 out, the river is planned again without it: two lanes
    BOOST_CHECK_EQUAL( both.Plan()->Width(), 2 );
}


BOOST_AUTO_TEST_CASE( SwapAdvice )
{
    // Two nets crossed between the connectors: one swap at the end takes the dive away
    using BUILD = PNS::BRAID_RIVER_BUILD;

    std::vector<BUILD::PAD> pads;

    auto pad = [&]( int aNet, double x, double y, bool aStart, bool aEnd )
    {
        BUILD::PAD p;
        p.m_id = (int) pads.size();
        p.m_net = aNet;
        p.m_pos = VECTOR2I( x * 1e6, y * 1e6 );
        p.m_size = VECTOR2I( 1e6, 1e6 );
        p.m_eitherLayer = true;
        p.m_atStart = aStart;
        p.m_atEnd = aEnd;
        pads.push_back( p );
    };

    pad( 1, 0, -1.27, true, false );
    pad( 2, 0, 1.27, true, false );
    pad( 1, 80, 1.27, false, true );
    pad( 2, 80, -1.27, false, true );

    BUILD b( { VECTOR2I( 20e6, 0 ), VECTOR2I( 60e6, 0 ) }, pads, BUILD::PARAMS() );
    BOOST_REQUIRE( b.IsValid() );
    BOOST_CHECK_GT( b.Plan()->ViaCount(), 0 );

    std::vector<BUILD::SWAP> ranked = b.SwapAdvice( { { 2, 3 } }, false, 5 );
    BOOST_REQUIRE_EQUAL( ranked.size(), 1u );
    BOOST_CHECK_EQUAL( ranked[0].m_after, 0 );
    BOOST_CHECK_EQUAL( ranked[0].m_before, b.Plan()->ViaCount() );

    std::vector<BUILD::SWAP> seq = b.SwapAdvice( { { 0, 1 }, { 2, 3 } }, true, 5 );
    BOOST_REQUIRE_EQUAL( seq.size(), 1u );
    BOOST_CHECK_EQUAL( seq[0].m_after, 0 );
}


BOOST_AUTO_TEST_CASE( BuildBanks )
{
    // A trunk river: a row of pins above the spine (a chip's side) to a row below (another's),
    // three nets.  On banks every pad is a terminal where it stands and its foot is straight
    using BUILD = PNS::BRAID_RIVER_BUILD;

    std::vector<BUILD::PAD> pads;

    auto pad = [&]( int aNet, double x, double y )
    {
        BUILD::PAD p;
        p.m_id = (int) pads.size();
        p.m_net = aNet;
        p.m_pos = VECTOR2I( x * 1e6, y * 1e6 );
        p.m_size = VECTOR2I( 0.3e6, 1.2e6 );
        pads.push_back( p );
    };

    // Above at x 1, 2, 3; below at 7, 8, 9 (a pitch wider than the events' gap), in the same
    // order: no net crosses another
    pad( 1, 1.0, -2.0 );
    pad( 2, 2.0, -2.0 );
    pad( 3, 3.0, -2.0 );
    pad( 1, 7.0, 2.0 );
    pad( 2, 8.0, 2.0 );
    pad( 3, 9.0, 2.0 );

    BUILD::PARAMS params;
    params.m_bank = true;
    params.m_localLength = 0.0;
    params.m_endRoom = 2e5;
    params.m_orders = 1;
    params.m_detours = false;

    BUILD b( { VECTOR2I( 0, 0 ), VECTOR2I( 10e6, 0 ) }, pads, params );
    BOOST_REQUIRE( b.IsValid() );
    BOOST_CHECK_EQUAL( b.Plan()->Width(), 3 );

    for( const BUILD::NET_RESULT& r : b.Nets() )
    {
        BOOST_CHECK_MESSAGE( r.m_status == "river", r.m_status + ": " + r.m_why );

        // Each event's foot ends on its pad's own position along the spine: the event at the
        // pad's s, no lead
        const PNS::BRAID_RIVER::RUN* run = b.Plan()->RunOf( r.m_net );
        BOOST_REQUIRE( run );

        for( int ei : run->m_events )
        {
            const PNS::BRAID_RIVER::EVENT& e = b.Plan()->Events()[ei];
            BOOST_CHECK_SMALL( e.m_s - pads[e.m_contact].m_pos.x, 1e4 );
        }
    }
}


BOOST_AUTO_TEST_SUITE_END()
