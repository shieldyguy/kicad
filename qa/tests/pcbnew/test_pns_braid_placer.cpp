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

#include <board.h>
#include <footprint.h>
#include <pad.h>
#include <pcbnew_utils/board_test_utils.h>
#include <settings/settings_manager.h>

#include <router/pns_braid_placer.h>
#include <router/pns_itemset.h>
#include <router/pns_kicad_iface.h>
#include <router/pns_node.h>
#include <router/pns_router.h>
#include <router/pns_routing_settings.h>
#include <router/pns_segment.h>
#include <router/pns_sizes_settings.h>

#include <memory>
#include <vector>


/**
 * Braid router, milestone 1: the placement, branch and commit plumbing.
 *
 * Clicks lay down spine vertices; finishing commits the spine as one straight-segment track
 * on the start pad's net.  The interface records what reaches the board side of the commit.
 */
namespace
{

struct RECORDING_IFACE : public PNS_KICAD_IFACE_BASE
{
    void AddItem( PNS::ITEM* aItem ) override
    {
        if( aItem->Kind() == PNS::ITEM::SEGMENT_T )
            m_segments.push_back( static_cast<PNS::SEGMENT*>( aItem )->Seg() );

        m_nets.push_back( aItem->Net() );
        m_added++;
    }

    void Commit() override { m_commits++; }

    std::vector<SEG>             m_segments;
    std::vector<PNS::NET_HANDLE> m_nets;
    int                          m_added = 0;
    int                          m_commits = 0;
};


struct BRAID_PLACER_FIXTURE
{
    BRAID_PLACER_FIXTURE() : m_routingSettings( nullptr, "" ) {}

    void setUp()
    {
        KI_TEST::LoadBoard( m_settingsManager, "issue24772/fw16_MCIO8i", m_board );
        BOOST_REQUIRE( m_board );

        FOOTPRINT* connector = m_board->FindFootprintByReference( wxT( "MCIO1" ) );
        BOOST_REQUIRE( connector );

        m_pad = connector->FindPadByNumber( wxT( "B5" ) );
        BOOST_REQUIRE( m_pad );

        m_iface.SetBoard( m_board.get() );
        m_router.SetInterface( &m_iface );
        m_router.ClearWorld();
        m_router.SyncWorld();
        m_router.LoadSettings( &m_routingSettings );
        m_router.SetMode( PNS::PNS_MODE_ROUTE_BRAID );
        m_router.Settings().SetAllowDRCViolations( true );

        m_front = m_iface.GetPNSLayerFromBoardLayer( F_Cu );
        m_start = m_pad->GetPosition();
        m_startItem = m_router.GetWorld()->FindItemByParent( m_pad );
        BOOST_REQUIRE( m_startItem );

        PNS::SIZES_SETTINGS sizes( m_router.Sizes() );
        m_iface.SetStartLayerFromPCBNew( F_Cu );
        BOOST_REQUIRE( m_iface.ImportSizes( sizes, m_startItem, nullptr, m_start ) );
        m_router.UpdateSizes( sizes );
    }

    VECTOR2I mm( double aX, double aY ) const
    {
        return m_start + VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
    }

    SETTINGS_MANAGER       m_settingsManager;
    std::unique_ptr<BOARD> m_board;
    PAD*                   m_pad = nullptr;
    PNS::ROUTER            m_router;
    RECORDING_IFACE        m_iface;
    PNS::ROUTING_SETTINGS  m_routingSettings;
    int                    m_front = 0;
    VECTOR2I               m_start;
    PNS::ITEM*             m_startItem = nullptr;
};

} // namespace


BOOST_FIXTURE_TEST_SUITE( PnsBraidPlacer, BRAID_PLACER_FIXTURE )


BOOST_AUTO_TEST_CASE( CommitsSpineAsOneTrack )
{
    setUp();

    BOOST_REQUIRE_MESSAGE( m_router.StartRouting( m_start, m_startItem, m_front ),
                           m_router.FailureReason() );

    PNS::BRAID_PLACER* placer = dynamic_cast<PNS::BRAID_PLACER*>( m_router.Placer() );
    BOOST_REQUIRE( placer );

    const VECTOR2I a = mm( 0, 5 );
    const VECTOR2I b = mm( 4, 9 );
    const VECTOR2I c = mm( 4, 15 );

    // Each click fixes a spine vertex and keeps routing
    BOOST_REQUIRE( m_router.Move( a, nullptr ) );
    BOOST_CHECK( !m_router.FixRoute( a, nullptr, false, false ) );
    BOOST_REQUIRE( m_router.Move( b, nullptr ) );
    BOOST_CHECK( !m_router.FixRoute( b, nullptr, false, false ) );
    BOOST_REQUIRE( m_router.Move( c, nullptr ) );
    BOOST_CHECK( !m_router.FixRoute( c, nullptr, false, false ) );

    BOOST_CHECK_EQUAL( placer->Spine().size(), 4 );
    BOOST_CHECK_EQUAL( m_iface.m_commits, 0 );

    // The preview is the whole spine plus the head
    BOOST_REQUIRE( m_router.Move( mm( 8, 15 ), nullptr ) );
    BOOST_REQUIRE_EQUAL( placer->Traces().Size(), 1 );

    // A double-click finishes on the last fixed vertex and commits once
    BOOST_CHECK( m_router.FixRoute( mm( 8, 15 ), nullptr, true, false ) );
    m_router.StopRouting();

    BOOST_CHECK_EQUAL( m_iface.m_commits, 1 );
    BOOST_REQUIRE_EQUAL( m_iface.m_segments.size(), 3 );

    const std::vector<VECTOR2I> spine = { m_start, a, b, c };

    // The node hands items over in index order, not spine order, so match each span once
    for( size_t i = 0; i + 1 < spine.size(); i++ )
    {
        int matches = 0;

        for( const SEG& seg : m_iface.m_segments )
        {
            if( seg.A == spine[i] && seg.B == spine[i + 1] )
                matches++;
        }

        BOOST_CHECK_MESSAGE( matches == 1, "spine span " << i << " committed " << matches << " times" );
    }

    for( PNS::NET_HANDLE net : m_iface.m_nets )
        BOOST_CHECK( net == m_startItem->Net() );

    // The world now holds the track, so routing after it sees it as copper
    std::set<PNS::ITEM*> inNet;
    m_router.GetWorld()->AllItemsInNet( m_startItem->Net(), inNet, PNS::ITEM::SEGMENT_T );

    int found = 0;

    for( PNS::ITEM* item : inNet )
    {
        const SEG& seg = static_cast<PNS::SEGMENT*>( item )->Seg();

        for( size_t i = 0; i + 1 < spine.size(); i++ )
        {
            if( seg.A == spine[i] && seg.B == spine[i + 1] )
                found++;
        }
    }

    BOOST_CHECK_EQUAL( found, 3 );
}


BOOST_AUTO_TEST_CASE( UndoAndAbortCommitNothing )
{
    setUp();

    BOOST_REQUIRE( m_router.StartRouting( m_start, m_startItem, m_front ) );

    PNS::BRAID_PLACER* placer = dynamic_cast<PNS::BRAID_PLACER*>( m_router.Placer() );
    BOOST_REQUIRE( placer );

    BOOST_CHECK( !m_router.FixRoute( mm( 0, 5 ), nullptr, false, false ) );
    BOOST_CHECK( !m_router.FixRoute( mm( 5, 5 ), nullptr, false, false ) );
    BOOST_CHECK_EQUAL( placer->Spine().size(), 3 );

    std::optional<VECTOR2I> back = m_router.UndoLastSegment();
    BOOST_REQUIRE( back );
    BOOST_CHECK_EQUAL( *back, mm( 0, 5 ) );
    BOOST_CHECK_EQUAL( placer->Spine().size(), 2 );

    m_router.AbortPlacement();
    m_router.StopRouting();

    BOOST_CHECK_EQUAL( m_iface.m_commits, 0 );
    BOOST_CHECK_EQUAL( m_iface.m_added, 0 );
}


BOOST_AUTO_TEST_SUITE_END()
