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



/// One spelling per partition: each group sorted by start lane, the groups by their first.
ROWS canonicalGroups( ROWS aGroups, const NETS& aStart )
{
    auto lane =
            [&]( int aNet )
            {
                return (int) ( std::find( aStart.begin(), aStart.end(), aNet ) - aStart.begin() );
            };

    ROWS out;

    for( NETS& g : aGroups )
    {
        if( g.empty() )
            continue;

        std::sort( g.begin(), g.end(),
                   [&]( int a, int b )
                   {
                       return lane( a ) < lane( b );
                   } );

        out.push_back( g );
    }

    std::sort( out.begin(), out.end(),
               [&]( const NETS& a, const NETS& b )
               {
                   return lane( a.front() ) < lane( b.front() );
               } );

    return out;
}


/**
 * Every regrouping of every net of aPlan: the current plan first, each one valid, costed as
 * its own plan, none twice, the net moved and nothing else; and every legal one-net move
 * (surface, alone, join), worked out here by brute force, is offered.
 */
void checkRegroupings( const PNS::BRAID_PLAN& aPlan )
{
    const NETS& start = aPlan.StartOrder();
    const NETS& target = aPlan.TargetOrder();

    for( int net : start )
    {
        BOOST_TEST_CONTEXT( "net " << net )
        {
            std::vector<PNS::BRAID_PLAN::REGROUP> options = aPlan.Regroupings( net );

            BOOST_REQUIRE( !options.empty() );
            BOOST_CHECK( options.front().m_kind == PNS::BRAID_PLAN::REGROUP_KIND::CURRENT );
            checkRows( options.front().m_groups, aPlan.Groups() );
            BOOST_CHECK_EQUAL( options.front().m_viaCount, aPlan.ViaCount() );
            BOOST_CHECK_EQUAL( options.front().m_stageCount, aPlan.StageCount() );

            std::set<ROWS> offered;

            for( const PNS::BRAID_PLAN::REGROUP& option : options )
            {
                ROWS key = canonicalGroups( option.m_groups, start );

                BOOST_CHECK_MESSAGE( offered.insert( key ).second, "offered twice" );
                BOOST_CHECK( PNS::BRAID_PLAN::ValidGroups( option.m_groups, start, target ) );

                PNS::BRAID_PLAN plan( start, target, {}, option.m_groups );
                BOOST_CHECK( plan.UsesHandMadeGroups() );
                BOOST_CHECK_EQUAL( option.m_viaCount, plan.ViaCount() );
                BOOST_CHECK_EQUAL( option.m_stageCount, plan.StageCount() );

                // Only the net moved: every other net keeps its group mates
                for( const NETS& g : aPlan.Groups() )
                {
                    NETS rest;

                    for( int n : g )
                    {
                        if( n != net )
                            rest.push_back( n );
                    }

                    if( rest.empty() )
                        continue;

                    bool found = false;

                    for( const NETS& h : option.m_groups )
                    {
                        NETS hRest;

                        for( int n : h )
                        {
                            if( n != net )
                                hRest.push_back( n );
                        }

                        found |= hRest == rest;
                    }

                    BOOST_CHECK_MESSAGE( found, "a group other than the net's changed" );
                }

                if( option.m_kind == PNS::BRAID_PLAN::REGROUP_KIND::SURFACE )
                    BOOST_CHECK( !plan.Dives( net ) );
                else
                    BOOST_CHECK_EQUAL( plan.Dives( net ),
                                       option.m_kind != PNS::BRAID_PLAN::REGROUP_KIND::CURRENT
                                               || aPlan.Dives( net ) );
            }

            // Brute force: every one-move partition that is legal is offered, no other
            ROWS without = aPlan.Groups();

            for( NETS& g : without )
                g.erase( std::remove( g.begin(), g.end(), net ), g.end() );

            std::vector<ROWS> moves = { without };
            ROWS              alone = without;

            alone.push_back( { net } );
            moves.push_back( alone );

            for( size_t k = 0; k < without.size(); k++ )
            {
                ROWS joined = without;
                joined[k].push_back( net );
                moves.push_back( joined );
            }

            std::set<ROWS> legal = { canonicalGroups( aPlan.Groups(), start ) };

            for( const ROWS& move : moves )
            {
                ROWS key = canonicalGroups( move, start );

                if( PNS::BRAID_PLAN::ValidGroups( key, start, target ) )
                    legal.insert( key );
            }

            BOOST_CHECK( legal == offered );
        }
    }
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


/// Milestone 5: the regroupings of a swap.  The diving net has nowhere else to go; the kept
/// one may dive alone, for two more vias, but never join the other (they would cross).
BOOST_AUTO_TEST_CASE( RegroupSwap )
{
    PNS::BRAID_PLAN plan( { 0, 1 }, { 1, 0 }, {} );

    BOOST_REQUIRE( plan.IsValid() );
    checkRows( plan.Groups(), { { 1 } } );
    checkRegroupings( plan );

    BOOST_CHECK_EQUAL( plan.Regroupings( 1 ).size(), 1 );

    std::vector<PNS::BRAID_PLAN::REGROUP> options = plan.Regroupings( 0 );
    BOOST_REQUIRE_EQUAL( options.size(), 2 );
    BOOST_CHECK( options[1].m_kind == PNS::BRAID_PLAN::REGROUP_KIND::ALONE );
    checkRows( options[1].m_groups, { { 1 }, { 0 } } );
    BOOST_CHECK_EQUAL( options[1].m_viaCount, 4 );
    BOOST_CHECK_EQUAL( options[1].m_stageCount, 2 );

    BOOST_CHECK( plan.Regroupings( 7 ).empty() );
}


/// Milestone 5: a full reversal leaves no net a partner: only the kept net may dive, alone.
BOOST_AUTO_TEST_CASE( RegroupFullReversal )
{
    PNS::BRAID_PLAN plan( { 10, 11, 12, 13, 14 }, { 14, 13, 12, 11, 10 }, {} );

    BOOST_REQUIRE( plan.IsValid() );
    checkRegroupings( plan );

    for( int net : { 11, 12, 13, 14 } )
        BOOST_CHECK_EQUAL( plan.Regroupings( net ).size(), 1 );

    std::vector<PNS::BRAID_PLAN::REGROUP> options = plan.Regroupings( 10 );
    BOOST_REQUIRE_EQUAL( options.size(), 2 );
    BOOST_CHECK( options[1].m_kind == PNS::BRAID_PLAN::REGROUP_KIND::ALONE );
    BOOST_CHECK_EQUAL( options[1].m_viaCount, 10 );
    BOOST_CHECK_EQUAL( options[1].m_stageCount, 5 );
}


/**
 * Milestone 5: band A's permutation on the test board (J1 -> J2: lanes 0..7 leave as
 * 2 0 1 5 7 3 6 4).  Automatic: 0 1 3 4 up, (2 5 6) and (7) down, 8 vias.  Net 5 may join 7
 * (same cost, the stages stay two) or dive alone (a third stage); net 7 may go nowhere.  From
 * a worse hand-made plan with 3 down alone, surfacing 3 is cheaper.
 */
BOOST_AUTO_TEST_CASE( RegroupBandA )
{
    const NETS start = { 0, 1, 2, 3, 4, 5, 6, 7 };
    const NETS target = { 2, 0, 1, 5, 7, 3, 6, 4 };

    PNS::BRAID_PLAN plan( start, target, {} );

    BOOST_REQUIRE( plan.IsValid() );
    checkRows( plan.Groups(), { { 2, 5, 6 }, { 7 } } );
    BOOST_CHECK_EQUAL( plan.ViaCount(), 8 );
    checkRegroupings( plan );

    BOOST_CHECK_EQUAL( plan.Regroupings( 7 ).size(), 1 );

    std::vector<PNS::BRAID_PLAN::REGROUP> five = plan.Regroupings( 5 );
    BOOST_REQUIRE_EQUAL( five.size(), 3 );
    BOOST_CHECK( five[1].m_kind == PNS::BRAID_PLAN::REGROUP_KIND::ALONE );
    checkRows( five[1].m_groups, { { 2, 6 }, { 7 }, { 5 } } );
    BOOST_CHECK_EQUAL( five[1].m_viaCount, 8 );
    BOOST_CHECK_EQUAL( five[1].m_stageCount, 3 );
    BOOST_CHECK( five[2].m_kind == PNS::BRAID_PLAN::REGROUP_KIND::JOIN );
    BOOST_CHECK_EQUAL( five[2].m_group, 1 );
    checkRows( five[2].m_groups, { { 2, 6 }, { 5, 7 } } );
    BOOST_CHECK_EQUAL( five[2].m_viaCount, 8 );
    BOOST_CHECK_EQUAL( five[2].m_stageCount, 2 );

    // A kept net diving alone costs two more vias and a stage
    std::vector<PNS::BRAID_PLAN::REGROUP> zero = plan.Regroupings( 0 );
    BOOST_REQUIRE_GE( zero.size(), 2 );
    BOOST_CHECK( zero[1].m_kind == PNS::BRAID_PLAN::REGROUP_KIND::ALONE );
    BOOST_CHECK_EQUAL( zero[1].m_viaCount, 10 );

    // A worse plan by hand: surfacing its extra diver is offered, and cheaper
    PNS::BRAID_PLAN worse( start, target, {}, ROWS{ { 2, 5, 6 }, { 7 }, { 3 } } );

    BOOST_REQUIRE( worse.UsesHandMadeGroups() );
    BOOST_CHECK_EQUAL( worse.ViaCount(), 10 );
    checkRegroupings( worse );

    std::vector<PNS::BRAID_PLAN::REGROUP> three = worse.Regroupings( 3 );
    BOOST_REQUIRE_EQUAL( three.size(), 2 );
    BOOST_CHECK( three[1].m_kind == PNS::BRAID_PLAN::REGROUP_KIND::SURFACE );
    BOOST_CHECK_EQUAL( three[1].m_viaCount, 8 );
    checkRows( three[1].m_groups, { { 2, 5, 6 }, { 7 } } );

    // Illegal: 7 joining (2 5 6) would cross 6
    BOOST_CHECK( !PNS::BRAID_PLAN::ValidGroups( { { 2, 5, 6, 7 } }, start, target ) );

    for( const PNS::BRAID_PLAN::REGROUP& option : plan.Regroupings( 7 ) )
        BOOST_CHECK( canonicalGroups( option.m_groups, start ) != ROWS( { { 2, 5, 6, 7 } } ) );
}


/// Milestone 5: every prototype board's every net, checked the same way.
BOOST_AUTO_TEST_CASE( RegroupPrototypeBoards )
{
    for( const PROTOTYPE_BOARD& b : BOARDS )
    {
        BOOST_TEST_CONTEXT( b.name )
        {
            checkRegroupings( PNS::BRAID_PLAN( b.start, b.target, dueMap( b.due ) ) );
        }
    }
}


/**
 * Peel-offs: scheduling exits on a plan changes none of the plan.  Every net here rides to
 * the end of a straight spine, its pad ahead of the end in target order, so the stretches are
 * just the stage windows and the gaps between them, each with every net in the plan's order.
 */
BOOST_AUTO_TEST_CASE( ScheduleAllToEndKeepsThePlan )
{
    for( const PROTOTYPE_BOARD& b : BOARDS )
    {
        BOOST_TEST_CONTEXT( b.name )
        {
            PNS::BRAID_EXITS::SPINE spine;

            for( int y = 0; y <= 400; y += 4 )
                spine.m_points.emplace_back( 0.0, y );

            std::vector<PNS::BRAID_EXITS::NET> nets;

            for( int net : b.start )
            {
                int rank = (int) ( std::find( b.target.begin(), b.target.end(), net )
                                   - b.target.begin() );

                PNS::BRAID_EXITS::NET n;
                n.m_net = net;
                n.m_dest = VECTOR2D( 10.0 * rank, 500.0 );
                nets.push_back( n );
            }

            PNS::BRAID_EXITS exits( spine, nets );
            BOOST_REQUIRE( exits.IsValid() );
            checkRows( { exits.TargetOrder() }, { b.target } );

            PNS::BRAID_PLAN plan( b.start, b.target, dueMap( b.due ) );
            PNS::BRAID_PLAN before = plan;

            std::vector<PNS::BRAID_PLAN::STAGE_WINDOW> windows = plan.LayoutStages( 400.0 );
            BOOST_REQUIRE( plan.Schedule( exits, windows ) );
            BOOST_CHECK( plan.Problems().empty() );

            checkRows( plan.Groups(), before.Groups() );
            checkRows( stagesOf( plan ), b.stages );
            checkRows( plan.Orders(), before.Orders() );
            BOOST_CHECK_EQUAL( plan.ViaCount(), before.ViaCount() );
            BOOST_CHECK_EQUAL( plan.Regroupings( b.start.front() ).size(),
                               before.Regroupings( b.start.front() ).size() );

            BOOST_REQUIRE_EQUAL( plan.Stretches().size(), 2 * windows.size() + 1 );

            for( int k = 0; k < (int) plan.Stretches().size(); k++ )
            {
                const PNS::BRAID_EXITS::STRETCH& st = plan.Stretches()[k];

                BOOST_CHECK_EQUAL( st.m_stage, k % 2 ? k / 2 : -1 );
                checkRows( { st.m_from }, { plan.Orders()[k / 2] } );
                checkRows( { st.m_to }, { plan.Orders()[( k + 1 ) / 2] } );
            }
        }
    }
}


/**
 * (Trial 11) Differential pairs plan as one unit: four pairs (0,1) (2,3) (4,5) (6,7), the
 * pairs' order changed at the end.  Every pair dives or stays together, in one group, and its
 * two nets are neighbours in every lane order between the stages.  (The automatic groups never
 * split a pair side by side in both orders anyway: first fit puts its second net where its
 * first went.)  A hand-made group holding one net of a pair takes the other: before, the pair
 * was split across the layers.  A pair apart at one end plans as two nets.
 */
BOOST_AUTO_TEST_CASE( PairsPlanTogether )
{
    const NETS                             start = { 0, 1, 2, 3, 4, 5, 6, 7 };
    const NETS                             target = { 2, 3, 0, 1, 6, 7, 4, 5 };
    const std::vector<std::pair<int, int>> pairs = { { 0, 1 }, { 2, 3 }, { 4, 5 }, { 6, 7 } };

    auto groupOf =
            []( const PNS::BRAID_PLAN& aPlan, int aNet )
            {
                for( int g = 0; g < (int) aPlan.Groups().size(); g++ )
                {
                    for( int net : aPlan.Groups()[g] )
                    {
                        if( net == aNet )
                            return g;
                    }
                }

                return -1;
            };

    auto together =
            [&]( const PNS::BRAID_PLAN& aPlan )
            {
                for( const auto& [p, n] : pairs )
                {
                    if( groupOf( aPlan, p ) != groupOf( aPlan, n ) )
                        return false;

                    for( const NETS& order : aPlan.Orders() )
                    {
                        const auto ip = std::find( order.begin(), order.end(), p );
                        const auto in = std::find( order.begin(), order.end(), n );

                        if( std::abs( (int) ( ip - in ) ) != 1 )
                            return false;
                    }
                }

                return true;
            };

    PNS::BRAID_PLAN apart( start, target, {} );
    PNS::BRAID_PLAN paired( start, target, {}, std::nullopt, pairs );

    BOOST_TEST_MESSAGE( "without pairs: " << apart.Groups().size() << " groups, "
                        << apart.ViaCount() << " vias; with: " << paired.Groups().size()
                        << " groups, " << paired.ViaCount() << " vias" );

    BOOST_REQUIRE( paired.IsValid() );
    BOOST_CHECK( together( apart ) );
    BOOST_CHECK( together( paired ) );
    BOOST_CHECK_EQUAL( paired.PairsKept().size(), pairs.size() );
    BOOST_CHECK( !paired.UsesHandMadeGroups() );
    BOOST_CHECK( PNS::BRAID_PLAN::ValidGroups( paired.Groups(), start, target ) );

    // A hand-made group with one net of a pair takes the other (in order already: the user
    // sent net 0 down alone)
    PNS::BRAID_PLAN split( start, start, {}, ROWS{ { 0 } } );
    PNS::BRAID_PLAN handMade( start, start, {}, ROWS{ { 0 } }, pairs );

    BOOST_CHECK( split.UsesHandMadeGroups() );
    BOOST_CHECK( split.Dives( 0 ) && !split.Dives( 1 ) );
    BOOST_CHECK( handMade.UsesHandMadeGroups() );
    BOOST_REQUIRE_EQUAL( handMade.Groups().size(), 1 );
    BOOST_CHECK( handMade.Groups().front() == NETS( { 0, 1 } ) );
    BOOST_CHECK( handMade.Dives( 0 ) && handMade.Dives( 1 ) );

    // A pair apart at the end (6 between 4 and 5) is planned as two nets
    PNS::BRAID_PLAN broken( start, NETS{ 2, 3, 0, 1, 4, 6, 7, 5 }, {}, std::nullopt, pairs );

    BOOST_CHECK_EQUAL( broken.PairsKept().size(), 3 );
}


BOOST_AUTO_TEST_SUITE_END()
