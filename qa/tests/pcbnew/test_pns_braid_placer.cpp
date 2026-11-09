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
#include <netinfo.h>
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

#include "braid_qa_svg.h"

#include <chrono>
#include <memory>
#include <vector>


/**
 * Braid router, milestone 1: the placement, branch and commit plumbing.
 *
 * Clicks lay down spine vertices; finishing commits the spine as one straight-segment track
 * on the start pad's net.  The interface records what reaches the board side of the commit.
 *
 * Milestone 4 (first half): a bundle on the real board reads the live copper.
 *
 * With BRAID_QA_SVG_DIR set, every case writes a picture of itself there.
 */
namespace
{

struct RECORDING_IFACE : public PNS_KICAD_IFACE_BASE
{
    void AddItem( PNS::ITEM* aItem ) override
    {
        if( aItem->Kind() == PNS::ITEM::SEGMENT_T )
            m_segments.push_back( static_cast<PNS::SEGMENT*>( aItem )->Seg() );

        if( aItem->Kind() == PNS::ITEM::VIA_T )
            m_vias++;

        m_nets.push_back( aItem->Net() );
        m_added++;
    }

    void Commit() override { m_commits++; }

    std::vector<SEG>             m_segments;
    std::vector<PNS::NET_HANDLE> m_nets;
    int                          m_added = 0;
    int                          m_vias = 0;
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

const char* kindName( PNS::ITEM::PnsKind aKind )
{
    switch( aKind )
    {
    case PNS::ITEM::SOLID_T:   return "pad";
    case PNS::ITEM::SEGMENT_T: return "segment";
    case PNS::ITEM::ARC_T:     return "arc";
    case PNS::ITEM::VIA_T:     return "via";
    case PNS::ITEM::HOLE_T:    return "hole";
    default:                   return "item";
    }
}


std::string netName( PNS::NET_HANDLE aNet )
{
    return aNet ? static_cast<NETINFO_ITEM*>( aNet )->GetNetname().ToStdString()
                : std::string( "(none)" );
}


std::string caseName()
{
    return "PnsBraidPlacer_" + boost::unit_test::framework::current_test_case().p_name.get();
}


/// A picture of committed segments over the board's copper around them.
void segmentsPicture( BOARD* aBoard, const std::vector<SEG>& aSegs, int aWidth )
{
    if( !BRAID_QA::SVG::Enabled() || aSegs.empty() )
        return;

    BRAID_QA::SVG svg( caseName() );
    BOX2I         area( aSegs.front().A );

    for( const SEG& seg : aSegs )
    {
        area.Merge( seg.A );
        area.Merge( seg.B );
    }

    area.Inflate( pcbIUScale.mmToIU( 2 ) );

    for( const SEG& seg : aSegs )
        svg.Track( seg, aWidth, BRAID_QA::FRONT_COLOR );

    svg.Include( area.GetOrigin() );
    svg.Include( area.GetEnd() );
    BRAID_QA::DrawBoardCopper( svg, aBoard, area );

    // The board copper went in after the track: draw the track again on top
    for( const SEG& seg : aSegs )
        svg.Track( seg, aWidth, BRAID_QA::FRONT_COLOR );

    svg.Caption( "committed spine track, F.Cu red; board copper grey" );
    BOOST_CHECK( svg.Write() );
}

/**
 * Milestone 5: the cost of a frame while the user drags a spine vertex.  The placer must be
 * editing a bundle whose spine runs aFrom -> aTo; a vertex goes in two thirds of the way along
 * and is dragged sideways a millimetre in twenty frames, as the mouse would, once asking the
 * world every probe and once through the probe cache.  A frame is what the tool does per drag
 * event: the edit (the rebuild) and the router's redraw (which marks violations).  Prints the
 * numbers; over 16 ms it warns, not fails, as a loaded machine may be slow.
 */
void dragTiming( PNS::ROUTER& aRouter, PNS::BRAID_PLACER* aPlacer, const VECTOR2I& aFrom,
                 const VECTOR2I& aTo, const std::string& aName )
{
    using CLOCK = std::chrono::steady_clock;

    BOOST_REQUIRE( aPlacer->IsEditing() );

    const VECTOR2D along = VECTOR2D( aTo - aFrom ) / VECTOR2D( aTo - aFrom ).EuclideanNorm();
    const VECTOR2D across( -along.y, along.x );
    const VECTOR2I grab = aFrom + ( aTo - aFrom ) * 2 / 3;
    const int      vertex = aPlacer->InsertSpineVertex( grab, pcbIUScale.mmToIU( 0.5 ) );

    BOOST_REQUIRE_GE( vertex, 1 );

    double meanMs[2] = { 0.0, 0.0 };

    for( bool caching : { false, true } )
    {
        aPlacer->SetProbeCaching( caching );
        aPlacer->MoveSpineVertex( vertex, grab );

        const int hits0 = aPlacer->ProbeCacheHits();
        const int misses0 = aPlacer->ProbeCacheMisses();
        double    total = 0.0;
        double    worst = 0.0;
        double    bundle = 0.0;
        const int frames = 20;

        for( int k = 1; k <= frames; k++ )
        {
            const VECTOR2D offset = across * (double) pcbIUScale.mmToIU( 0.05 * k );
            const VECTOR2I p = grab + VECTOR2I( KiROUND( offset.x ), KiROUND( offset.y ) );

            CLOCK::time_point t0 = CLOCK::now();

            BOOST_REQUIRE( aPlacer->MoveSpineVertex( vertex, p ) );
            BOOST_REQUIRE( aRouter.Move( p, nullptr ) );

            double ms = std::chrono::duration<double, std::milli>( CLOCK::now() - t0 ).count();

            BOOST_REQUIRE( aPlacer->Bundle() );
            total += ms;
            worst = std::max( worst, ms );
            bundle += aPlacer->LastBundleMs();
        }

        meanMs[caching] = total / frames;

        // The collision count is made once the drag is over, at the button's release
        aPlacer->Collisions();

        BOOST_TEST_MESSAGE( aName << ( caching ? ", probe cache on" : ", probe cache off" )
                            << ": drag frame " << total / frames << " ms mean, " << worst
                            << " ms worst (bundle rebuild " << bundle / frames << " ms); "
                            << aPlacer->ProbeCacheHits() - hits0 << " probes from the cache, "
                            << aPlacer->ProbeCacheMisses() - misses0 << " asked; collision "
                            << "count at release " << aPlacer->LastCollisionMs() << " ms" );
    }

    BOOST_WARN_MESSAGE( meanMs[1] < 16.0, aName << ": a drag frame took " << meanMs[1]
                                                << " ms, over the 16 ms target" );
}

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

    segmentsPicture( m_board.get(), m_iface.m_segments, m_router.Sizes().TrackWidth() );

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

    // Nothing committed: the picture is the spine that was undone and aborted
    segmentsPicture( m_board.get(), { SEG( m_start, mm( 0, 5 ) ), SEG( mm( 0, 5 ), mm( 5, 5 ) ) },
                     m_router.Sizes().TrackWidth() );
}


/**
 * A bundle on the real board, its spine crossing existing copper: three B.Cu tracks at 45
 * degrees (stages must keep clear of them) and an F.Cu power track (an underpass), between
 * the board's 5 mm grid of stitching vias.  The body must not collide with anything; the
 * straight pieces to and from the pads (fanout's business) are counted and reported.
 */
BOOST_AUTO_TEST_CASE( BundleReadsLiveCopper )
{
    setUp();

    FOOTPRINT* mcio = m_board->FindFootprintByReference( wxT( "MCIO1" ) );
    BOOST_REQUIRE( mcio );

    // PCI.RX0- .. RX3- on MCIO1; each net's other pad is on IN1
    std::vector<PAD*>       pads;
    std::vector<PNS::ITEM*> items;

    for( const wxString& number : { wxT( "A3" ), wxT( "A6" ), wxT( "A15" ), wxT( "A18" ) } )
    {
        PAD* pad = mcio->FindPadByNumber( number );
        BOOST_REQUIRE( pad );
        pads.push_back( pad );

        PNS::ITEM* item = m_router.GetWorld()->FindItemByParent( pad );
        BOOST_REQUIRE( item );
        items.push_back( item );
    }

    PNS::SIZES_SETTINGS sizes( m_router.Sizes() );
    BOOST_REQUIRE( m_iface.ImportSizes( sizes, items[0], nullptr, pads[0]->GetPosition() ) );
    m_router.UpdateSizes( sizes );

    auto at =
            []( double aX, double aY )
            {
                return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
            };

    const VECTOR2I start = at( 47.5, 68.5 );
    const VECTOR2I end = at( 47.5, 99 );

    BOOST_REQUIRE_MESSAGE( m_router.StartRouting( start, nullptr, m_front ),
                           m_router.FailureReason() );

    PNS::BRAID_PLACER* placer = dynamic_cast<PNS::BRAID_PLACER*>( m_router.Placer() );
    BOOST_REQUIRE( placer );

    placer->SetBundlePads( items );
    BOOST_REQUIRE( placer->IsBundle() );

    BOOST_REQUIRE( m_router.Move( end, nullptr ) );
    BOOST_CHECK( !m_router.FixRoute( end, nullptr, false, false ) );

    // Interactive cost: a few frames with the head wobbling at the end, as the mouse would
    double bundleMs = 0.0;
    double collisionMs = 0.0;
    int    probes = 0;
    int    frames = 0;

    for( int k = 0; k < 10; k++ )
    {
        BOOST_REQUIRE( m_router.Move( end + VECTOR2I( 0, pcbIUScale.mmToIU( 0.01 * k ) ), nullptr ) );
        BOOST_REQUIRE( placer->Bundle() );

        // The count is made on asking; ask, as the status does after a click
        placer->Collisions();
        bundleMs += placer->LastBundleMs();
        collisionMs += placer->LastCollisionMs();
        probes += placer->Bundle()->ProbeCount();
        frames++;
    }

    BOOST_TEST_MESSAGE( "rebuild per frame: bundle " << bundleMs / frames << " ms ("
                        << probes / frames << " probes), collision count "
                        << collisionMs / frames << " ms" );

    // The head back on the last vertex: the bundle as it would be committed
    BOOST_REQUIRE( m_router.Move( end, nullptr ) );

    const PNS::BRAID_BUNDLE* bundle = placer->Bundle();
    BOOST_REQUIRE( bundle );

    const int front = m_iface.GetPNSLayerFromBoardLayer( F_Cu );
    const int back = m_iface.GetPNSLayerFromBoardLayer( B_Cu );

    BOOST_TEST_MESSAGE( "bundle: " << bundle->Runs().size() << " nets, " << bundle->ViaCount()
                        << " vias, " << bundle->Windows().size() << " stages, "
                        << bundle->Underpasses().size() << " underpasses, "
                        << bundle->Blocked( front ).size() << " F.Cu and "
                        << bundle->Blocked( back ).size() << " B.Cu blocked spans, pitch "
                        << bundle->Pitch() << ", fits " << bundle->Fits() );

    for( const PNS::BRAID_BUNDLE::PROBLEM& problem : bundle->Problems() )
    {
        BOOST_TEST_MESSAGE( "problem: " << PNS::BRAID_BUNDLE::ProblemName( problem.m_kind )
                            << " at " << problem.m_s0 << " .. " << problem.m_s1 );
    }

    for( const PNS::BRAID_PLACER::COLLISION& c : placer->CollisionList() )
    {
        BOOST_TEST_MESSAGE( ( c.m_body ? "body" : c.m_padPiece ? "pad piece" : "body (hit by a pad piece)" ) << " "
                            << ( c.m_kind == PNS::ITEM::VIA_T ? "via" : "segment" ) << " "
                            << c.m_seg << " layer " << c.m_layer << " net "
                            << netName( c.m_net ) << " hits a "
                            << kindName( c.m_obstacleKind ) << " of net "
                            << netName( c.m_obstacleNet )
                            << ( c.m_obstacleParent ? "" : " (bundle piece)" ) );
    }

    BOOST_TEST_MESSAGE( "collisions: " << placer->Collisions() << " in all, "
                        << placer->BodyCollisions() << " in the body" );

    // The spine crosses copper on both layers, and the bundle saw it
    BOOST_CHECK( !bundle->Blocked( front ).empty() );
    BOOST_CHECK( !bundle->Blocked( back ).empty() );
    BOOST_CHECK_GE( bundle->Underpasses().size(), 1 );
    BOOST_CHECK( bundle->Fits() );
    BOOST_CHECK_EQUAL( placer->BodyCollisions(), 0 );

    if( BRAID_QA::SVG::Enabled() )
    {
        BRAID_QA::SVG svg( caseName() );
        BOX2I         area( bundle->RoundedSpine().front() );

        for( const PNS::BRAID_BUNDLE::RUN& run : bundle->Runs() )
        {
            for( const PNS::BRAID_BUNDLE::PIECE& piece : run.m_pieces )
            {
                if( piece.m_kind == PNS::BRAID_BUNDLE::PIECE_KIND::VIA )
                    area.Merge( piece.m_pos );
                else
                    area.Merge( piece.m_line.BBox() );
            }
        }

        area.Inflate( pcbIUScale.mmToIU( 1 ) );
        BRAID_QA::DrawBoardCopper( svg, m_board.get(), area );
        BRAID_QA::DrawBundle( svg, *bundle, front, back, sizes.TrackWidth(), sizes.ViaDiameter(),
                              sizes.ViaDrill(), pcbIUScale.mmToIU( 0.4 ) );

        for( const PNS::BRAID_PLACER::COLLISION& c : placer->CollisionList() )
        {
            svg.Circle( ( c.m_seg.A + c.m_seg.B ) / 2, pcbIUScale.mmToIU( 0.5 ), "none", 1.0,
                        c.m_body ? "#ff00ff" : "#ff7f0e", pcbIUScale.mmToIU( 0.05 ) );
        }

        // Framed on the body; the pad pieces run off it to MCIO1 above and IN1 below right
        BOX2I frame( bundle->RoundedSpine().front() );

        for( const VECTOR2I& p : bundle->RoundedSpine() )
            frame.Merge( p );

        frame.Inflate( pcbIUScale.mmToIU( 12 ), pcbIUScale.mmToIU( 4 ) );
        svg.Frame( frame );

        std::ostringstream caption;
        caption << "collisions " << placer->Collisions() << ", body " << placer->BodyCollisions()
                << "; circled: magenta body, orange pad pieces";
        svg.Caption( caption.str() );

        std::ostringstream timing;
        timing << "rebuild " << ( bundleMs + collisionMs ) / frames
               << " ms per frame; pad pieces run off the frame to MCIO1 and IN1";
        svg.Caption( timing.str() );
        BOOST_CHECK( svg.Write() );
    }

    // Finishing the drawing starts editing and commits nothing; finishing again commits it all
    // at once
    BOOST_CHECK( !m_router.FixRoute( end, nullptr, true, false ) );
    BOOST_CHECK( placer->IsEditing() );
    BOOST_CHECK_EQUAL( m_iface.m_commits, 0 );
    BOOST_CHECK( m_router.FixRoute( end, nullptr, true, false ) );
    m_router.StopRouting();
    BOOST_CHECK_EQUAL( m_iface.m_commits, 1 );
}


/// Milestone 5: a frame of a dragged spine vertex on this dense board.
BOOST_AUTO_TEST_CASE( DragTimingOnFw16 )
{
    setUp();

    FOOTPRINT* mcio = m_board->FindFootprintByReference( wxT( "MCIO1" ) );
    BOOST_REQUIRE( mcio );

    std::vector<PNS::ITEM*> items;

    for( const wxString& number : { wxT( "A3" ), wxT( "A6" ), wxT( "A15" ), wxT( "A18" ) } )
    {
        PAD* pad = mcio->FindPadByNumber( number );
        BOOST_REQUIRE( pad );
        items.push_back( m_router.GetWorld()->FindItemByParent( pad ) );
        BOOST_REQUIRE( items.back() );
    }

    PNS::SIZES_SETTINGS sizes( m_router.Sizes() );
    BOOST_REQUIRE( m_iface.ImportSizes( sizes, items[0], nullptr, mcio->GetPosition() ) );
    m_router.UpdateSizes( sizes );

    const VECTOR2I start( pcbIUScale.mmToIU( 47.5 ), pcbIUScale.mmToIU( 68.5 ) );
    const VECTOR2I end( pcbIUScale.mmToIU( 47.5 ), pcbIUScale.mmToIU( 99 ) );

    BOOST_REQUIRE( m_router.StartRouting( start, nullptr, m_front ) );

    PNS::BRAID_PLACER* placer = dynamic_cast<PNS::BRAID_PLACER*>( m_router.Placer() );
    BOOST_REQUIRE( placer );

    placer->SetBundlePads( items );
    BOOST_REQUIRE( m_router.Move( end, nullptr ) );
    BOOST_CHECK( !m_router.FixRoute( end, nullptr, false, false ) );
    BOOST_CHECK( !m_router.FixRoute( end, nullptr, true, false ) );

    dragTiming( m_router, placer, start, end, "fw16" );

    m_router.AbortPlacement();
    m_router.StopRouting();
    BOOST_CHECK_EQUAL( m_iface.m_commits, 0 );
}


BOOST_AUTO_TEST_SUITE_END()


/**
 * Milestone 4 (second half), on braid-router's test board (qa/data/pcbnew/braid_test, made by
 * braid-router's testboard/make_board.py): three bands of SMD connectors, each a straight spine
 * from 3 mm right of the start column to 3 mm left of the end column, across what is in the
 * way.  The body must not collide with anything; the straight pieces to and from the pads
 * (fanout's business) are counted and reported.
 */
namespace
{

struct BRAID_TEST_BOARD_FIXTURE
{
    BRAID_TEST_BOARD_FIXTURE() : m_routingSettings( nullptr, "" ) {}

    void setUp()
    {
        KI_TEST::LoadBoard( m_settingsManager, "braid_test/braid_test", m_board );
        BOOST_REQUIRE( m_board );

        m_iface.SetBoard( m_board.get() );
        m_router.SetInterface( &m_iface );
        m_router.ClearWorld();
        m_router.SyncWorld();
        m_router.LoadSettings( &m_routingSettings );
        m_router.SetMode( PNS::PNS_MODE_ROUTE_BRAID );
        m_router.Settings().SetAllowDRCViolations( true );
        m_iface.SetStartLayerFromPCBNew( F_Cu );

        m_front = m_iface.GetPNSLayerFromBoardLayer( F_Cu );
        m_back = m_iface.GetPNSLayerFromBoardLayer( B_Cu );
    }

    /**
     * Route a band: every pad of aFrom is a bundle pad, the spine runs from 3 mm past aFrom's
     * column to 3 mm short of aTo's, through the middle of aFrom's pads; straight, or through
     * aBends (board coordinates, mm) clicked on the way.  Leaves the bundle previewed, not
     * committed.
     */
    PNS::BRAID_PLACER* band( const wxString& aFrom, const wxString& aTo,
                             const std::vector<VECTOR2D>& aBends = {} )
    {
        FOOTPRINT* from = m_board->FindFootprintByReference( aFrom );
        FOOTPRINT* to = m_board->FindFootprintByReference( aTo );
        BOOST_REQUIRE( from && to );

        std::vector<PNS::ITEM*> items;
        BOX2I                   column;

        for( PAD* pad : from->Pads() )
        {
            PNS::ITEM* item = m_router.GetWorld()->FindItemByParent( pad );
            BOOST_REQUIRE( item );
            items.push_back( item );

            if( items.size() == 1 )
                column = BOX2I( pad->GetPosition() );
            else
                column.Merge( pad->GetPosition() );
        }

        PNS::SIZES_SETTINGS sizes( m_router.Sizes() );
        BOOST_REQUIRE( m_iface.ImportSizes( sizes, items[0], nullptr, from->GetPosition() ) );
        m_router.UpdateSizes( sizes );

        const int y = column.Centre().y;

        m_spineStart = VECTOR2I( from->GetPosition().x + pcbIUScale.mmToIU( 3 ), y );
        m_spineEnd = VECTOR2I( to->GetPosition().x - pcbIUScale.mmToIU( 3 ), y );

        BOOST_REQUIRE_MESSAGE( m_router.StartRouting( m_spineStart, nullptr, m_front ),
                               m_router.FailureReason() );

        PNS::BRAID_PLACER* placer = dynamic_cast<PNS::BRAID_PLACER*>( m_router.Placer() );
        BOOST_REQUIRE( placer );

        placer->SetBundlePads( items );
        BOOST_REQUIRE( placer->IsBundle() );

        m_drawn = { m_spineStart };

        for( const VECTOR2D& bend : aBends )
        {
            const VECTOR2I p( pcbIUScale.mmToIU( bend.x ), pcbIUScale.mmToIU( bend.y ) );

            BOOST_REQUIRE( m_router.Move( p, nullptr ) );
            BOOST_CHECK( !m_router.FixRoute( p, nullptr, false, false ) );
            m_drawn.push_back( p );
        }

        m_drawn.push_back( m_spineEnd );

        BOOST_REQUIRE( m_router.Move( m_spineEnd, nullptr ) );
        BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, false, false ) );

        // Interactive cost: a few frames with the head wobbling at the end, as the mouse would
        double bundleMs = 0.0;
        double collisionMs = 0.0;
        int    probes = 0;
        int    frames = 0;

        for( int k = 0; k < 10; k++ )
        {
            BOOST_REQUIRE( m_router.Move( m_spineEnd + VECTOR2I( pcbIUScale.mmToIU( 0.01 * k ), 0 ),
                                          nullptr ) );
            BOOST_REQUIRE( placer->Bundle() );

            // The count is made on asking; ask, as the status does after a click
            placer->Collisions();
            bundleMs += placer->LastBundleMs();
            collisionMs += placer->LastCollisionMs();
            probes += placer->Bundle()->ProbeCount();
            frames++;
        }

        m_frameMs = ( bundleMs + collisionMs ) / frames;

        BOOST_TEST_MESSAGE( caseName() << ": rebuild per frame: bundle " << bundleMs / frames
                            << " ms (" << probes / frames << " probes), collision count "
                            << collisionMs / frames << " ms" );

        // The head back on the last vertex: the bundle as it would be committed
        BOOST_REQUIRE( m_router.Move( m_spineEnd, nullptr ) );
        BOOST_REQUIRE( placer->Bundle() );

        report( placer );
        return placer;
    }

    void report( PNS::BRAID_PLACER* aPlacer )
    {
        const PNS::BRAID_BUNDLE* bundle = aPlacer->Bundle();

        BOOST_TEST_MESSAGE( "bundle: " << bundle->Runs().size() << " nets, " << bundle->ViaCount()
                            << " vias, " << bundle->Windows().size() << " stages, "
                            << bundle->Underpasses().size() << " underpasses, "
                            << bundle->Deflections().size() << " detours, "
                            << bundle->Blocked( m_front ).size() << " F.Cu and "
                            << bundle->Blocked( m_back ).size() << " B.Cu blocked spans, pitch "
                            << bundle->Pitch() << ", fits " << bundle->Fits() );

        for( const PNS::BRAID_BUNDLE::DEFLECTION& d : bundle->Deflections() )
        {
            BOOST_TEST_MESSAGE( "detour " << d.m_from << " .. " << d.m_to << " shift "
                                          << d.m_shift / 1e6 << " mm" );
        }

        for( const PNS::BRAID_BUNDLE::PROBLEM& problem : bundle->Problems() )
        {
            BOOST_TEST_MESSAGE( "problem: " << PNS::BRAID_BUNDLE::ProblemName( problem.m_kind )
                                << " at " << problem.m_s0 << " .. " << problem.m_s1 );
        }

        for( const PNS::BRAID_PLACER::COLLISION& c : aPlacer->CollisionList() )
        {
            BOOST_TEST_MESSAGE( ( c.m_body ? "body" : c.m_padPiece ? "pad piece" : "body (hit by a pad piece)" ) << " "
                                << ( c.m_kind == PNS::ITEM::VIA_T ? "via" : "segment" ) << " "
                                << c.m_seg << " layer " << c.m_layer << " net "
                                << netName( c.m_net ) << " hits a "
                                << kindName( c.m_obstacleKind ) << " of net "
                                << netName( c.m_obstacleNet )
                                << ( c.m_obstacleParent ? "" : " (bundle piece)" ) );
        }

        for( const auto& [label, text] : aPlacer->Status() )
            BOOST_TEST_MESSAGE( "status " << label << ": " << text );

        BOOST_TEST_MESSAGE( caseName() << ": collisions " << aPlacer->Collisions() << " in all, "
                            << aPlacer->BodyCollisions() << " in the body" );
    }

    void picture( PNS::BRAID_PLACER* aPlacer )
    {
        if( !BRAID_QA::SVG::Enabled() )
            return;

        const PNS::BRAID_BUNDLE* bundle = aPlacer->Bundle();
        BRAID_QA::SVG            svg( caseName() );
        BOX2I                    area( bundle->RoundedSpine().front() );

        for( const PNS::BRAID_BUNDLE::RUN& run : bundle->Runs() )
        {
            area.Merge( run.m_startPad );
            area.Merge( run.m_endPad );

            for( const PNS::BRAID_BUNDLE::PIECE& piece : run.m_pieces )
            {
                if( piece.m_kind == PNS::BRAID_BUNDLE::PIECE_KIND::VIA )
                    area.Merge( piece.m_pos );
                else
                    area.Merge( piece.m_line.BBox() );
            }
        }

        area.Inflate( pcbIUScale.mmToIU( 2 ) );
        BRAID_QA::DrawBoardCopper( svg, m_board.get(), area );

        // The spine as the user drew it
        svg.Polyline( m_drawn, pcbIUScale.mmToIU( 0.04 ), "#7f7f7f", 0.6 );

        const PNS::SIZES_SETTINGS& sizes = m_router.Sizes();
        BRAID_QA::DrawBundle( svg, *bundle, m_front, m_back, sizes.TrackWidth(),
                              sizes.ViaDiameter(), sizes.ViaDrill(), 0 );

        for( const PNS::BRAID_PLACER::COLLISION& c : aPlacer->CollisionList() )
        {
            svg.Circle( ( c.m_seg.A + c.m_seg.B ) / 2, pcbIUScale.mmToIU( 0.5 ), "none", 1.0,
                        c.m_body ? "#ff00ff" : "#ff7f0e", pcbIUScale.mmToIU( 0.05 ) );
        }

        std::ostringstream caption;
        caption << "collisions " << aPlacer->Collisions() << ", body " << aPlacer->BodyCollisions()
                << "; circled: magenta body, orange pad pieces; rebuild " << m_frameMs
                << " ms per frame";
        svg.Caption( caption.str() );

        for( const auto& [label, text] : aPlacer->Status() )
            svg.Caption( "status " + label.ToStdString() + ": " + text.ToStdString() );

        BOOST_CHECK( svg.Write() );
    }

    SETTINGS_MANAGER       m_settingsManager;
    std::unique_ptr<BOARD> m_board;
    PNS::ROUTER            m_router;
    RECORDING_IFACE        m_iface;
    PNS::ROUTING_SETTINGS  m_routingSettings;
    int                    m_front = 0;
    int                    m_back = 0;
    VECTOR2I               m_spineStart;
    VECTOR2I               m_spineEnd;
    std::vector<VECTOR2I>  m_drawn;
    double                 m_frameMs = 0.0;
};

} // namespace


BOOST_FIXTURE_TEST_SUITE( PnsBraidTestBoard, BRAID_TEST_BOARD_FIXTURE )


/**
 * Band C, J5 -> J6, four nets in the same order: an F.Cu track across (an underpass), a B.Cu
 * track across (no stage, none is needed anyway; the underpass vias keep off it), and two
 * vias of another net in the way (copper on both layers: a detour).
 */
BOOST_AUTO_TEST_CASE( BandCUnderTrackAroundVias )
{
    setUp();

    PNS::BRAID_PLACER*       placer = band( wxT( "J5" ), wxT( "J6" ) );
    const PNS::BRAID_BUNDLE* bundle = placer->Bundle();

    picture( placer );

    BOOST_CHECK_EQUAL( bundle->Plan()->StageCount(), 0 );
    BOOST_CHECK( bundle->Windows().empty() );
    BOOST_CHECK_GE( bundle->Underpasses().size(), 1 );
    BOOST_CHECK_GE( bundle->Deflections().size(), 1 );
    BOOST_CHECK_EQUAL( bundle->BlockedBothCount(), 0 );
    BOOST_CHECK( bundle->Fits() );
    BOOST_CHECK_EQUAL( placer->BodyCollisions(), 0 );

    // Finishing the drawing starts editing; accepting commits the whole bundle in one go
    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_CHECK( placer->IsEditing() );
    BOOST_CHECK( m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    m_router.StopRouting();
    BOOST_CHECK_EQUAL( m_iface.m_commits, 1 );
}


/**
 * Band A, J1 -> J2, eight nets shuffled: the straight spine runs over the mounting holes H1
 * and H2, so it swings around what it would hit.
 */
BOOST_AUTO_TEST_CASE( BandAAroundHoles )
{
    setUp();

    PNS::BRAID_PLACER*       placer = band( wxT( "J1" ), wxT( "J2" ) );
    const PNS::BRAID_BUNDLE* bundle = placer->Bundle();

    picture( placer );

    BOOST_CHECK_GT( bundle->Plan()->StageCount(), 0 );
    BOOST_CHECK_GE( bundle->Deflections().size(), 1 );
    BOOST_CHECK_EQUAL( bundle->BlockedBothCount(), 0 );
    BOOST_CHECK( bundle->Fits() );
    BOOST_CHECK_EQUAL( placer->BodyCollisions(), 0 );

    m_router.StopRouting();
}


/**
 * Band B, J3 -> J4, six nets reversed onto a through-hole header: the full reversal, and the
 * hole H3 on the straight spine.
 */
/**
 * Milestone 5: band B drawn, then edited.  Finishing the drawing starts editing and commits
 * nothing; a vertex is inserted, moved and removed, a stage nudged, the bundle rebuilt each
 * time with nothing in its body colliding; accepting commits it all at once.
 */
BOOST_AUTO_TEST_CASE( BandBEditThenCommit )
{
    setUp();

    PNS::BRAID_PLACER* placer = band( wxT( "J3" ), wxT( "J4" ) );

    BOOST_CHECK( !placer->IsEditing() );
    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_REQUIRE( placer->IsEditing() );
    BOOST_CHECK_EQUAL( m_iface.m_commits, 0 );
    BOOST_REQUIRE( placer->Bundle() );
    BOOST_CHECK_EQUAL( placer->Spine().size(), 2 );
    BOOST_CHECK_EQUAL( placer->BodyCollisions(), 0 );

    const std::vector<VECTOR2I> drawn = placer->Spine();
    const std::vector<VECTOR2I> rounded = placer->Bundle()->RoundedSpine();
    const int                   vias = placer->Bundle()->ViaCount();

    // The status says it is being edited, first
    BOOST_REQUIRE( !placer->Status( false ).empty() );
    BOOST_CHECK( placer->Status( false ).front().first == wxT( "Editing" ) );

    // The mouse moving changes nothing while editing; drawing's undo does nothing either
    BOOST_CHECK( m_router.Move( m_spineEnd + VECTOR2I( 0, pcbIUScale.mmToIU( 3 ) ), nullptr ) );
    BOOST_CHECK( placer->Spine() == drawn );
    BOOST_CHECK( !m_router.UndoLastSegment() );
    BOOST_CHECK_EQUAL( placer->Spine().size(), 2 );

    // Insert: on the bundle, between the vertices; far off it, nothing.  Seven eighths of the
    // way along, clear of the detour around H3 in the middle: a corner on the hole would be
    // blocked on both layers, which the bundle reports rather than routes.
    const VECTOR2I grab = m_spineStart + ( m_spineEnd - m_spineStart ) * 7 / 8;

    BOOST_CHECK_EQUAL( placer->InsertSpineVertex( grab + VECTOR2I( 0, pcbIUScale.mmToIU( 20 ) ),
                                                  pcbIUScale.mmToIU( 1 ) ), -1 );
    BOOST_CHECK_EQUAL( placer->InsertSpineVertex( grab + VECTOR2I( 0, pcbIUScale.mmToIU( 0.3 ) ),
                                                  pcbIUScale.mmToIU( 1 ) ), 1 );
    BOOST_REQUIRE_EQUAL( placer->Spine().size(), 3 );
    BOOST_CHECK_EQUAL( placer->Spine()[1], grab );

    // Move it: the bundle follows, its body still clear of the board
    BOOST_CHECK( placer->MoveSpineVertex( 1, grab + VECTOR2I( 0, pcbIUScale.mmToIU( 0.5 ) ) ) );
    BOOST_REQUIRE( placer->Bundle() );
    BOOST_CHECK( placer->Bundle()->RoundedSpine() != rounded );
    report( placer );
    picture( placer );
    BOOST_CHECK_EQUAL( placer->BodyCollisions(), 0 );

    // Remove it: the bundle is what it was; never below two vertices
    BOOST_CHECK( placer->RemoveSpineVertex( 1 ) );
    BOOST_CHECK( placer->Spine() == drawn );
    BOOST_CHECK( placer->Bundle()->RoundedSpine() == rounded );
    BOOST_CHECK_EQUAL( placer->Bundle()->ViaCount(), vias );
    BOOST_CHECK( !placer->RemoveSpineVertex( 1 ) );
    BOOST_CHECK_EQUAL( placer->Spine().size(), 2 );

    // Nudge the last stage a millimetre along: it moves, legally
    const PNS::BRAID_BUNDLE* bundle = placer->Bundle();
    const int                stages = (int) bundle->Windows().size();

    BOOST_REQUIRE_GT( stages, 0 );
    BOOST_CHECK( !placer->NudgeStage( stages, pcbIUScale.mmToIU( 1 ) ) );
    BOOST_CHECK( placer->NudgeStage( stages - 1, pcbIUScale.mmToIU( 1 ) ) );

    bundle = placer->Bundle();
    BOOST_REQUIRE( bundle );
    BOOST_TEST_MESSAGE( "stage " << stages - 1 << " nudged by "
                        << bundle->StageNudge( stages - 1 ) / 1e6 << " mm for 1 mm asked" );
    BOOST_CHECK_NE( bundle->StageNudge( stages - 1 ), 0.0 );
    BOOST_CHECK( bundle->Fits() );
    BOOST_CHECK_EQUAL( placer->BodyCollisions(), 0 );

    const int expectedVias = bundle->ViaCount();

    // Accept: one commit, every via of the edited bundle
    BOOST_CHECK( m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_CHECK( !placer->IsEditing() );
    m_router.StopRouting();

    BOOST_CHECK_EQUAL( m_iface.m_commits, 1 );
    BOOST_CHECK_EQUAL( m_iface.m_vias, expectedVias );
}


/// Milestone 5: Esc while editing commits nothing.
BOOST_AUTO_TEST_CASE( BandAEditCancel )
{
    setUp();

    PNS::BRAID_PLACER* placer = band( wxT( "J1" ), wxT( "J2" ) );

    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_REQUIRE( placer->IsEditing() );
    BOOST_CHECK( placer->MoveSpineVertex( 1, m_spineEnd + VECTOR2I( 0, pcbIUScale.mmToIU( 1 ) ) ) );

    m_router.AbortPlacement();
    m_router.CommitRouting();

    BOOST_CHECK_EQUAL( m_iface.m_commits, 0 );
    BOOST_CHECK_EQUAL( m_iface.m_added, 0 );
}


/// Milestone 5: a frame of a dragged spine vertex on band A.
BOOST_AUTO_TEST_CASE( BandADragTiming )
{
    setUp();

    PNS::BRAID_PLACER* placer = band( wxT( "J1" ), wxT( "J2" ) );

    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    dragTiming( m_router, placer, m_spineStart, m_spineEnd, "band A" );

    m_router.AbortPlacement();
    m_router.StopRouting();
}


/**
 * Band A as the user drew it by hand: a bend right beside H1 (the bundle turns over the hole)
 * and another shortly before H2, the stretch after it running over H2.  Both holes must be
 * passed, wherever on the spine they sit.
 */
BOOST_AUTO_TEST_CASE( BandABentSpineAroundHoles )
{
    setUp();

    PNS::BRAID_PLACER* placer = band( wxT( "J1" ), wxT( "J2" ),
                                      { VECTOR2D( 86, 60 ), VECTOR2D( 106, 65 ) } );
    const PNS::BRAID_BUNDLE* bundle = placer->Bundle();

    picture( placer );

    BOOST_CHECK_GE( bundle->Deflections().size(), 1 );
    BOOST_CHECK_EQUAL( bundle->BlockedBothCount(), 0 );
    BOOST_CHECK( bundle->Fits() );
    BOOST_CHECK_EQUAL( placer->BodyCollisions(), 0 );

    m_router.StopRouting();
}


/**
 * Band C drawn as a zigzag: the diagonal between the two bends passes over both OBS_V vias,
 * on its straight part, not at a corner.
 */
BOOST_AUTO_TEST_CASE( BandCZigzagAroundVias )
{
    setUp();

    PNS::BRAID_PLACER* placer = band( wxT( "J5" ), wxT( "J6" ),
                                      { VECTOR2D( 114, 114.5 ), VECTOR2D( 130, 125 ) } );
    const PNS::BRAID_BUNDLE* bundle = placer->Bundle();

    picture( placer );

    BOOST_CHECK_GE( bundle->Deflections().size(), 1 );
    BOOST_CHECK_EQUAL( bundle->BlockedBothCount(), 0 );
    BOOST_CHECK( bundle->Fits() );
    BOOST_CHECK_EQUAL( placer->BodyCollisions(), 0 );

    m_router.StopRouting();
}


/**
 * Every vertex of a two-vertex and of a three-vertex spine on band A dragged through small
 * steps, as the tool does while a square handle is dragged: each step must move the vertex,
 * keep a valid bundle and change it.
 */
BOOST_AUTO_TEST_CASE( BandADragEveryVertex )
{
    for( const std::vector<VECTOR2D>& bends : { std::vector<VECTOR2D>(),
                                                std::vector<VECTOR2D>{ VECTOR2D( 80, 62 ) } } )
    {
        setUp();

        PNS::BRAID_PLACER* placer = band( wxT( "J1" ), wxT( "J2" ), bends );

        BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
        BOOST_REQUIRE( placer->IsEditing() );

        for( int vertex = 0; vertex < (int) placer->Spine().size(); vertex++ )
        {
            BOOST_TEST_CONTEXT( "spine of " << placer->Spine().size() << ", vertex " << vertex )
            {
                const VECTOR2I origin = placer->Spine()[vertex];

                for( int k = 1; k <= 10; k++ )
                {
                    const VECTOR2I p = origin + VECTOR2I( pcbIUScale.mmToIU( 0.05 * k ),
                                                          pcbIUScale.mmToIU( 0.1 * k ) );
                    const std::vector<VECTOR2I> before = placer->Bundle()->RoundedSpine();

                    BOOST_REQUIRE( placer->MoveSpineVertex( vertex, p ) );
                    BOOST_REQUIRE( m_router.Move( p, nullptr ) );
                    BOOST_CHECK( placer->Spine()[vertex] == p );
                    BOOST_REQUIRE( placer->Bundle() );
                    BOOST_CHECK( placer->Bundle()->RoundedSpine() != before );
                    BOOST_CHECK( placer->IsEditing() );
                }

                BOOST_REQUIRE( placer->MoveSpineVertex( vertex, origin ) );
            }
        }

        // A move that leaves no bundle (the only other vertex onto it) still moves the vertex;
        // the last bundle stays on show, marked stale, and may not be accepted.  Moving the
        // vertex away again brings a bundle back.
        if( placer->Spine().size() == 2 )
        {
            const VECTOR2I first = placer->Spine()[0];
            const VECTOR2I second = placer->Spine()[1];

            BOOST_CHECK( placer->MoveSpineVertex( 0, second ) );
            BOOST_CHECK( placer->Spine()[0] == second );
            BOOST_REQUIRE( placer->Bundle() );
            BOOST_CHECK( placer->IsBundleStale() );
            BOOST_CHECK( !placer->CommitRefusal().IsEmpty() );
            BOOST_CHECK( !m_router.FixRoute( second, nullptr, true, false ) );
            BOOST_CHECK( placer->IsEditing() );
            BOOST_CHECK_EQUAL( m_iface.m_commits, 0 );

            BOOST_CHECK( placer->MoveSpineVertex( 0, first ) );
            BOOST_REQUIRE( placer->Bundle() );
            BOOST_CHECK( !placer->IsBundleStale() );
        }

        m_router.AbortPlacement();
        m_router.StopRouting();
        BOOST_CHECK_EQUAL( m_iface.m_commits, 0 );
    }
}


BOOST_AUTO_TEST_CASE( BandBReversalAroundHole )
{
    setUp();

    PNS::BRAID_PLACER*       placer = band( wxT( "J3" ), wxT( "J4" ) );
    const PNS::BRAID_BUNDLE* bundle = placer->Bundle();

    picture( placer );

    BOOST_CHECK_GT( bundle->Plan()->StageCount(), 0 );
    BOOST_CHECK_GE( bundle->Deflections().size(), 1 );
    BOOST_CHECK_EQUAL( bundle->BlockedBothCount(), 0 );
    BOOST_CHECK( bundle->Fits() );
    BOOST_CHECK_EQUAL( placer->BodyCollisions(), 0 );

    m_router.StopRouting();
}


BOOST_AUTO_TEST_SUITE_END()
