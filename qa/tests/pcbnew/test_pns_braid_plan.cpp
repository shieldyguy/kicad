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

#include <router/pns_braid_plan.h>

#include <algorithm>
#include <map>
#include <set>
#include <string>
#include <vector>


/**
 * Braid router, milestone 2: the pure topology planner.
 *
 * The board tables are the braid-router prototype's own output for the initial state of each
 * of its boards (`npx tsx scripts/dump-plan-fixtures.ts` in braid-router), not worked out by
 * hand.  `due` is indexed by net; `either` lists the nets that land on through-hole pads.
 */
namespace
{

using NETS = std::vector<int>;
using ROWS = std::vector<std::vector<int>>;

struct PROTOTYPE_BOARD
{
    std::string         name;
    NETS                start;
    NETS                target;
    std::vector<double> due;
    NETS                either;
    ROWS                stages;
    ROWS                orders;
    int                 inversions;
    int                 underpasses;
    int                 vias;
};


const std::vector<PROTOTYPE_BOARD> BOARDS = {
    { "sensor",
      { 0, 1, 2, 4, 3, 5 },
      { 1, 0, 3, 4, 5, 2 },
      { 130.1232541127458, 116.1232541127458, 352.124134512584, 352.124134512584,
        352.124134512584, 352.124134512584 },
      { 2, 3, 4, 5 },
      { { 1, 2 }, { 3 } },
      { { 0, 1, 2, 4, 3, 5 }, { 1, 0, 4, 3, 5, 2 }, { 1, 0, 3, 4, 5, 2 } },
      5, 0, 5 },
    { "microsd",
      { 0, 1, 2, 3, 4, 5 },
      { 4, 5, 1, 0, 2, 3 },
      { 339.2862874479793, 339.2862874479793, 339.2862874479793, 339.2862874479793,
        339.2862874479793, 339.2862874479793 },
      {},
      { { 1 }, { 4, 5 } },
      { { 0, 1, 2, 3, 4, 5 }, { 1, 0, 2, 3, 4, 5 }, { 4, 5, 1, 0, 2, 3 } },
      9, 0, 6 },
    { "testpoints",
      { 0, 1, 2, 3, 4, 5 },
      { 0, 2, 4, 5, 3, 1 },
      { 44, 59.106741853629934, 126.2053655631864, 165.12528276891248, 284.7532260434974,
        324.7273678606978 },
      {},
      { { 1 }, { 3 } },
      { { 0, 1, 2, 3, 4, 5 }, { 0, 2, 3, 4, 5, 1 }, { 0, 2, 4, 5, 3, 1 } },
      6, 0, 4 },
    { "fpc",
      { 0, 1, 2, 3, 4, 5 },
      { 5, 4, 3, 2, 1, 0 },
      { 360.1412618591573, 360.1412618591573, 360.1412618591573, 360.1412618591573,
        360.1412618591573, 360.1412618591573 },
      {},
      { { 1 }, { 2 }, { 3 }, { 4 }, { 5 } },
      { { 0, 1, 2, 3, 4, 5 },
        { 1, 0, 2, 3, 4, 5 },
        { 2, 1, 0, 3, 4, 5 },
        { 3, 2, 1, 0, 4, 5 },
        { 4, 3, 2, 1, 0, 5 },
        { 5, 4, 3, 2, 1, 0 } },
      15, 0, 10 },
    { "breakout",
      { 0, 1, 2, 3, 4, 5, 6, 7 },
      { 5, 2, 7, 0, 4, 1, 6, 3 },
      { 194.1454055291886, 225.7539348736283, 154.21816808005553, 185.82681411268882,
        245.71748711317917, 134.25454121438275, 205.79037720680395, 174.18178951832306 },
      { 0, 1, 2, 3, 4, 5, 6, 7 },
      { { 5, 7 }, { 2, 4, 6 } },
      { { 0, 1, 2, 3, 4, 5, 6, 7 }, { 5, 7, 0, 1, 2, 3, 4, 6 }, { 5, 2, 7, 0, 4, 1, 6, 3 } },
      15, 0, 7 },
    // One underpass: the prototype's 12 vias include it, which is geometry, so the via count
    // is not checked here.
    { "traffic",
      { 0, 1, 2, 3, 4, 5 },
      { 1, 0, 2, 4, 3, 5 },
      { 356.3232735177528, 356.3232735177528, 356.3232735177528, 356.3232735177528,
        356.3232735177528, 356.3232735177528 },
      { 0, 1, 2, 3, 4, 5 },
      { { 1, 4 } },
      { { 0, 1, 2, 3, 4, 5 }, { 1, 0, 2, 4, 3, 5 } },
      2, 1, 12 },
};


std::map<int, double> dueMap( const std::vector<double>& aDue )
{
    std::map<int, double> out;

    for( int net = 0; net < (int) aDue.size(); net++ )
        out[net] = aDue[net];

    return out;
}


std::map<int, double> flatDue( const NETS& aNets )
{
    std::map<int, double> out;

    for( int net : aNets )
        out[net] = 100.0;

    return out;
}


void checkRows( const ROWS& aGot, const ROWS& aWant )
{
    BOOST_REQUIRE_EQUAL( aGot.size(), aWant.size() );

    for( size_t i = 0; i < aWant.size(); i++ )
    {
        BOOST_TEST_CONTEXT( "row " << i )
        {
            BOOST_CHECK_EQUAL_COLLECTIONS( aGot[i].begin(), aGot[i].end(), aWant[i].begin(),
                                           aWant[i].end() );
        }
    }
}


ROWS stagesOf( const PNS::BRAID_PLAN& aPlan )
{
    ROWS out;

    for( int k = 0; k < aPlan.StageCount(); k++ )
        out.push_back( aPlan.StageNets( k ) );

    return out;
}

} // namespace


BOOST_AUTO_TEST_SUITE( PnsBraidPlan )


BOOST_AUTO_TEST_CASE( MatchesPrototypeBoards )
{
    for( const PROTOTYPE_BOARD& b : BOARDS )
    {
        BOOST_TEST_CONTEXT( b.name )
        {
            PNS::BRAID_PLAN plan( b.start, b.target, dueMap( b.due ) );

            BOOST_REQUIRE( plan.IsValid() );
            BOOST_CHECK( !plan.UsesHandMadeGroups() );

            checkRows( stagesOf( plan ), b.stages );
            checkRows( plan.Orders(), b.orders );
            BOOST_CHECK_EQUAL( plan.InversionCount(), b.inversions );

            if( b.underpasses == 0 )
            {
                std::set<int> either( b.either.begin(), b.either.end() );
                BOOST_CHECK_EQUAL( plan.ViaCount( either ), b.vias );
            }

            // F.Cu keeps every start net that never dives, in start order.
            NETS kept;

            for( int net : b.start )
            {
                bool inStage = false;

                for( const NETS& stage : b.stages )
                    inStage = inStage || std::count( stage.begin(), stage.end(), net );

                BOOST_CHECK_EQUAL( plan.Dives( net ), inStage );

                if( !plan.Dives( net ) )
                    kept.push_back( net );
            }

            BOOST_CHECK_EQUAL_COLLECTIONS( plan.Kept().begin(), plan.Kept().end(), kept.begin(),
                                           kept.end() );

            // The lane lookup reads the orders.
            for( int k = 0; k <= plan.StageCount(); k++ )
            {
                for( int lane = 0; lane < (int) b.orders[k].size(); lane++ )
                    BOOST_CHECK_EQUAL( plan.LaneAt( b.orders[k][lane], k ), lane );
            }

            // The last order is the target.
            const NETS& last = plan.Orders().back();
            BOOST_CHECK_EQUAL_COLLECTIONS( last.begin(), last.end(), b.target.begin(),
                                           b.target.end() );
        }
    }
}


BOOST_AUTO_TEST_CASE( IdentityHasNoStages )
{
    NETS            nets = { 0, 1, 2, 3, 4 };
    PNS::BRAID_PLAN plan( nets, nets, flatDue( nets ) );

    BOOST_REQUIRE( plan.IsValid() );
    BOOST_CHECK_EQUAL( plan.StageCount(), 0 );
    BOOST_CHECK( plan.Groups().empty() );
    BOOST_CHECK_EQUAL( plan.ViaCount( { 0, 1, 2, 3, 4 } ), 0 );
    BOOST_CHECK_EQUAL( plan.InversionCount(), 0 );
    BOOST_CHECK_EQUAL_COLLECTIONS( plan.Kept().begin(), plan.Kept().end(), nets.begin(),
                                   nets.end() );
    checkRows( plan.Orders(), { nets } );
    BOOST_CHECK_EQUAL( plan.LaneAt( 3, 0 ), 3 );
    BOOST_CHECK_EQUAL( plan.LaneAt( 3, 1 ), -1 );
    BOOST_CHECK_EQUAL( plan.LaneAt( 9, 0 ), -1 );
}


BOOST_AUTO_TEST_CASE( FullReversal )
{
    NETS            start = { 10, 11, 12, 13, 14 };
    NETS            target = { 14, 13, 12, 11, 10 };
    PNS::BRAID_PLAN plan( start, target, flatDue( start ) );

    BOOST_REQUIRE( plan.IsValid() );

    // Every LIS has length one; the tie goes to the first lane.
    BOOST_CHECK_EQUAL_COLLECTIONS( plan.Kept().begin(), plan.Kept().end(), start.begin(),
                                   start.begin() + 1 );
    checkRows( plan.Groups(), { { 11 }, { 12 }, { 13 }, { 14 } } );
    checkRows( stagesOf( plan ), { { 11 }, { 12 }, { 13 }, { 14 } } );
    BOOST_CHECK_EQUAL( plan.ViaCount(), 8 );
    BOOST_CHECK_EQUAL( plan.ViaCount( { 14 } ), 7 );
    BOOST_CHECK_EQUAL( plan.ViaCount( { 11 } ), 8 );
    BOOST_CHECK_EQUAL( plan.InversionCount(), 10 );

    const NETS& last = plan.Orders().back();
    BOOST_CHECK_EQUAL_COLLECTIONS( last.begin(), last.end(), target.begin(), target.end() );
}


BOOST_AUTO_TEST_CASE( DueOrdersStages )
{
    // The fpc reversal again, with the later lanes due first: stages run in reverse group
    // order, and equal dues keep group order.
    NETS                  start = { 0, 1, 2, 3, 4, 5 };
    NETS                  target = { 5, 4, 3, 2, 1, 0 };
    std::map<int, double> due = { { 0, 9 }, { 1, 9 }, { 2, 9 }, { 3, 9 }, { 4, 5 }, { 5, 1 } };
    PNS::BRAID_PLAN       plan( start, target, due );

    BOOST_REQUIRE( plan.IsValid() );
    NETS want = { 4, 3, 0, 1, 2 };
    BOOST_CHECK_EQUAL_COLLECTIONS( plan.StageOrder().begin(), plan.StageOrder().end(),
                                   want.begin(), want.end() );

    const NETS& last = plan.Orders().back();
    BOOST_CHECK_EQUAL_COLLECTIONS( last.begin(), last.end(), target.begin(), target.end() );
}


BOOST_AUTO_TEST_CASE( HandMadeGroupsUsedWhenValid )
{
    // The sensor board, regrouped by hand: 1 and 2 dive together (given out of lane order),
    // 4 alone, and 0 3 5 stay up.
    const PROTOTYPE_BOARD& b = BOARDS[0];
    ROWS                   groups = { { 2, 1 }, { 4 } };

    BOOST_CHECK( PNS::BRAID_PLAN::ValidGroups( groups, b.start, b.target ) );

    PNS::BRAID_PLAN plan( b.start, b.target, dueMap( b.due ), groups );

    BOOST_REQUIRE( plan.IsValid() );
    BOOST_CHECK( plan.UsesHandMadeGroups() );
    checkRows( plan.Groups(), { { 1, 2 }, { 4 } } );

    NETS kept = { 0, 3, 5 };
    BOOST_CHECK_EQUAL_COLLECTIONS( plan.Kept().begin(), plan.Kept().end(), kept.begin(),
                                   kept.end() );
    BOOST_CHECK_EQUAL( plan.ViaCount( { 2, 3, 4, 5 } ), 5 );

    const NETS& last = plan.Orders().back();
    BOOST_CHECK_EQUAL_COLLECTIONS( last.begin(), last.end(), b.target.begin(), b.target.end() );
}


BOOST_AUTO_TEST_CASE( InvalidHandMadeGroupsFallBack )
{
    const PROTOTYPE_BOARD& b = BOARDS[0];

    const std::vector<ROWS> bad = {
        { { 1, 0 } },       // 0 before 1 in lane order, but 1 before 0 in the target
        { { 1 }, { 1 } },   // a net twice
        { { 1 }, {} },      // an empty group
        { { 1, 2 } },       // F.Cu left out of order: 0 4 3 5
        { { 1, 2 }, { 7 } } // a net that is not in the bundle
    };

    for( size_t i = 0; i < bad.size(); i++ )
    {
        BOOST_TEST_CONTEXT( "set " << i )
        {
            BOOST_CHECK( !PNS::BRAID_PLAN::ValidGroups( bad[i], b.start, b.target ) );

            PNS::BRAID_PLAN plan( b.start, b.target, dueMap( b.due ), bad[i] );

            BOOST_REQUIRE( plan.IsValid() );
            BOOST_CHECK( !plan.UsesHandMadeGroups() );
            checkRows( stagesOf( plan ), b.stages );
            checkRows( plan.Orders(), b.orders );
        }
    }
}


BOOST_AUTO_TEST_CASE( LisTieBreaks )
{
    NETS got = PNS::BRAID_PLAN::LisIndices( { 1, 0, 3, 2 } );
    NETS want = { 0, 2 };
    BOOST_CHECK_EQUAL_COLLECTIONS( got.begin(), got.end(), want.begin(), want.end() );

    got = PNS::BRAID_PLAN::LisIndices( { 2, 0, 1, 3 } );
    want = { 1, 2, 3 };
    BOOST_CHECK_EQUAL_COLLECTIONS( got.begin(), got.end(), want.begin(), want.end() );
}


BOOST_AUTO_TEST_CASE( MismatchedOrdersAreInvalid )
{
    BOOST_CHECK( !PNS::BRAID_PLAN( { 0, 1, 2 }, { 0, 1, 3 }, {} ).IsValid() );
    BOOST_CHECK( !PNS::BRAID_PLAN( { 0, 1, 1 }, { 0, 1, 1 }, {} ).IsValid() );
    BOOST_CHECK( !PNS::BRAID_PLAN( { 0, 1 }, { 0, 1, 2 }, {} ).IsValid() );
}


BOOST_AUTO_TEST_SUITE_END()
