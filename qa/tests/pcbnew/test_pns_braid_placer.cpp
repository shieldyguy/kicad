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
#include <board_design_settings.h>
#include <footprint.h>
#include <netinfo.h>
#include <pad.h>
#include <pcb_track.h>
#include <pcbnew_utils/board_test_utils.h>
#include <project.h>
#include <project/project_file.h>
#include <settings/settings_manager.h>

#include <wx/ffile.h>
#include <wx/filename.h>

#include <router/braid_panel.h>
#include <router/braid_settings.h>
#include <router/pns_braid_placer.h>
#include <router/pns_itemset.h>
#include <router/pns_kicad_iface.h>
#include <router/pns_node.h>
#include <router/pns_router.h>
#include <router/pns_routing_settings.h>
#include <router/pns_segment.h>
#include <router/pns_sizes_settings.h>
#include <router/pns_via.h>

#include "braid_qa_shapes.h"
#include "braid_qa_svg.h"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <map>
#include <memory>
#include <sstream>
#include <set>
#include <sstream>
#include <tuple>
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
    /// A committed via as the board gets it.
    struct BOARD_VIA
    {
        VECTOR2I     m_pos;
        VIATYPE      m_type;
        PCB_LAYER_ID m_top;
        PCB_LAYER_ID m_bottom;
        bool         m_blind;
        bool         m_buried;
    };

    void AddItem( PNS::ITEM* aItem ) override
    {
        if( aItem->Kind() == PNS::ITEM::SEGMENT_T )
        {
            m_segments.push_back( static_cast<PNS::SEGMENT*>( aItem )->Seg() );
            m_segmentLayers.push_back( GetBoardLayerFromPNSLayer( aItem->Layers().Start() ) );
        }

        if( aItem->Kind() == PNS::ITEM::VIA_T )
        {
            m_vias++;

            // As PNS_KICAD_IFACE::createBoardItem() makes it: the type, then the layer pair
            PNS::VIA* via = static_cast<PNS::VIA*>( aItem );
            PCB_VIA   board( GetBoard() );

            board.SetViaType( via->ViaType() );
            board.SetLayerPair( GetBoardLayerFromPNSLayer( via->Layers().Start() ),
                                GetBoardLayerFromPNSLayer( via->Layers().End() ) );

            PCB_LAYER_ID top = UNDEFINED_LAYER;
            PCB_LAYER_ID bottom = UNDEFINED_LAYER;
            board.LayerPair( &top, &bottom );

            m_boardVias.push_back( { via->Pos(), board.GetViaType(), top, bottom,
                                     board.IsBlindVia(), board.IsBuriedVia() } );
        }

        m_nets.push_back( aItem->Net() );
        m_added++;
    }

    void Commit() override { m_commits++; }

    std::vector<SEG>             m_segments;
    std::vector<PCB_LAYER_ID>    m_segmentLayers;
    std::vector<BOARD_VIA>       m_boardVias;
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

        // Where a frame goes: per phase, with BRAID_PROFILE set in the environment
        const bool profile = getenv( "BRAID_PROFILE" ) != nullptr;

        PNS::BRAID_BUNDLE::ResetProfile();
        PNS::BRAID_BUNDLE::SetProfiling( profile );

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

        PNS::BRAID_BUNDLE::SetProfiling( false );

        if( profile )
        {
            BOOST_TEST_MESSAGE( aName << ( caching ? ", probe cache on" : ", probe cache off" )
                                << ", " << frames << " frames:\n"
                                << PNS::BRAID_BUNDLE::ProfileText() );
        }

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


/**
 * What the placer shows, as text: every piece of every run to the nanometre, how each fan
 * reached its pad, the problems, and the collisions (what hit, where; not which obstacle, as
 * that follows item addresses).  Two bundles with the same text are the same copper.
 */
std::string shownText( PNS::BRAID_PLACER* aPlacer )
{
    std::ostringstream out;
    const PNS::BRAID_BUNDLE* bundle = aPlacer->Bundle();

    if( !bundle )
        return "no bundle";

    out.precision( 17 );

    for( const PNS::BRAID_BUNDLE::RUN& run : bundle->Runs() )
    {
        out << "net " << run.m_net << " fans " << (int) run.m_startFan << " " << (int) run.m_endFan
            << ":";

        for( const PNS::BRAID_BUNDLE::PIECE& piece : run.m_pieces )
        {
            out << " [" << (int) piece.m_kind << " " << piece.m_layer << " " << piece.m_fan << " "
                << piece.m_pos.x << "," << piece.m_pos.y;

            for( int k = 0; k < piece.m_line.PointCount(); k++ )
                out << " " << piece.m_line.CPoint( k ).x << "," << piece.m_line.CPoint( k ).y;

            out << "]";
        }

        out << "\n";
    }

    for( const PNS::BRAID_BUNDLE::PROBLEM& problem : bundle->Problems() )
    {
        out << "problem " << PNS::BRAID_BUNDLE::ProblemName( problem.m_kind ) << " "
            << problem.m_s0 << " " << problem.m_s1 << "\n";
    }

    for( const PNS::BRAID_PLACER::COLLISION& c : aPlacer->CollisionList() )
    {
        out << "collision " << c.m_fan << " " << (int) c.m_kind << " " << c.m_layer << " " << c.m_seg.A
            << " " << c.m_seg.B << "\n";
    }

    return out.str();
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
        BOOST_TEST_MESSAGE( ( c.m_body ? "body" : c.m_fan ? "fan piece" : "body (hit by a fan piece)" ) << " "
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

        // Framed on the body; the fans run off it to MCIO1 above and IN1 below right
        BOX2I frame( bundle->RoundedSpine().front() );

        for( const VECTOR2I& p : bundle->RoundedSpine() )
            frame.Merge( p );

        frame.Inflate( pcbIUScale.mmToIU( 12 ), pcbIUScale.mmToIU( 4 ) );
        svg.Frame( frame );

        std::ostringstream caption;
        caption << "collisions " << placer->Collisions() << ", body " << placer->BodyCollisions()
                << "; circled: magenta body, orange fan pieces";
        svg.Caption( caption.str() );

        std::ostringstream timing;
        timing << "rebuild " << ( bundleMs + collisionMs ) / frames
               << " ms per frame; fans run off the frame to MCIO1 and IN1";
        svg.Caption( timing.str() );
        BOOST_CHECK( svg.Write() );
    }

    // Finishing the drawing starts editing and commits nothing.  On this routed board every
    // net's fan is left out at one end or the other: the bundle connects no net, so finishing
    // again is refused, in words, and nothing is committed (it used to commit the stubs)
    BOOST_CHECK( !m_router.FixRoute( end, nullptr, true, false ) );
    BOOST_CHECK( placer->IsEditing() );
    BOOST_CHECK_EQUAL( m_iface.m_commits, 0 );
    BOOST_TEST_MESSAGE( "refusal: " << placer->CommitRefusal() << "; " << placer->ConnectedNets()
                        << " nets connected" );
    BOOST_CHECK_EQUAL( placer->ConnectedNets(), 0 );
    BOOST_CHECK( placer->CommitRefusal().Contains( wxT( "no net would be connected" ) ) );
    BOOST_CHECK( !m_router.FixRoute( end, nullptr, true, false ) );
    BOOST_CHECK_EQUAL( m_iface.m_commits, 0 );
    m_router.AbortPlacement();
    m_router.StopRouting();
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


/**
 * The placer's short cuts (BRAID_PLACER::SetShortCuts: probes and the collision count passing
 * over candidates too far off for any clearance, fans taken from the bundle before, the fans of
 * the other build of the frame among them) change nothing: on the fw16 fixture, whose bundle is
 * built a second time with spread ends every frame, a vertex in the middle of the spine dragged
 * with them and without gives the same copper and the same collisions frame by frame.
 */
BOOST_AUTO_TEST_CASE( ShortCutsChangeNothingOnFw16 )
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
    BOOST_REQUIRE( placer->IsEditing() );

    // Vertices a quarter from each end hold the end stretches still; the drag is between them
    const VECTOR2I span = end - start;

    BOOST_REQUIRE_GE( placer->InsertSpineVertex( start + span / 4, pcbIUScale.mmToIU( 0.5 ) ), 1 );
    BOOST_REQUIRE_GE( placer->InsertSpineVertex( start + span * 3 / 4, pcbIUScale.mmToIU( 0.5 ) ), 1 );

    const VECTOR2I grab = start + span / 2;
    const int      vertex = placer->InsertSpineVertex( grab, pcbIUScale.mmToIU( 0.5 ) );

    BOOST_REQUIRE_GE( vertex, 1 );

    // Sideways, and also over the tip of the first via row, so the far end gets edits that do
    // and do not change it
    std::vector<VECTOR2I> path;

    for( int k = 1; k <= 8; k++ )
        path.push_back( grab + VECTOR2I( pcbIUScale.mmToIU( 0.1 * k ), pcbIUScale.mmToIU( 0.05 * k ) ) );

    std::vector<std::string> with;
    int                      reused = 0;
    int                      probes[2] = { 0, 0 };

    for( bool shortCuts : { true, false } )
    {
        placer->SetShortCuts( shortCuts );
        BOOST_REQUIRE( placer->MoveSpineVertex( vertex, grab + VECTOR2I( 0, 1 ) ) );
        BOOST_REQUIRE( placer->MoveSpineVertex( vertex, grab ) );

        for( size_t k = 0; k < path.size(); k++ )
        {
            BOOST_REQUIRE( placer->MoveSpineVertex( vertex, path[k] ) );
            BOOST_REQUIRE( placer->Bundle() );

            const std::string text = shownText( placer );

            // Both builds of the frame count (the one with spread ends too)
            probes[shortCuts] += placer->Bundle()->ProbeCount();

            if( shortCuts )
            {
                with.push_back( text );
                reused += placer->Bundle()->FanReused( 0 );
                continue;
            }

            BOOST_CHECK_MESSAGE( text == with[k], "frame " << k << " differs without the short "
                                                           "cuts:\n" << with[k] << "---\n" << text );
            BOOST_CHECK( !placer->Bundle()->FanReused( 0 ) && !placer->Bundle()->FanReused( 1 ) );
        }
    }

    BOOST_TEST_MESSAGE( "short cuts: " << path.size() << " frames, " << reused
                        << " with the start fan reused; probes " << probes[1] << " with, "
                        << probes[0] << " without" );

    // The drag must exercise the fans' reuse: the start's in the bundle shown, and both fans
    // of the second build (with the lanes spread at the ends), which only the probes show
    BOOST_CHECK_GT( reused, 0 );
    BOOST_CHECK_LT( probes[1], probes[0] );

    placer->SetShortCuts( true );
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

    void setUp( const wxString& aBoard = wxT( "braid_test/braid_test" ) )
    {
        KI_TEST::LoadBoard( m_settingsManager, aBoard, m_board );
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

        // The routing layer pair, as the tool sets it from the frame's
        if( m_pair )
        {
            sizes.ClearLayerPairs();
            sizes.AddLayerPair( m_iface.GetPNSLayerFromBoardLayer( m_pair->first ),
                                m_iface.GetPNSLayerFromBoardLayer( m_pair->second ) );
        }

        m_router.UpdateSizes( sizes );

        const int y = column.Centre().y;

        m_spineStart = VECTOR2I( from->GetPosition().x + pcbIUScale.mmToIU( 3 ), y );
        m_spineEnd = VECTOR2I( to->GetPosition().x - pcbIUScale.mmToIU( 3 ), y );

        BOOST_REQUIRE_MESSAGE( m_router.StartRouting( m_spineStart, nullptr, m_front ),
                               m_router.FailureReason() );

        PNS::BRAID_PLACER* placer = dynamic_cast<PNS::BRAID_PLACER*>( m_router.Placer() );
        BOOST_REQUIRE( placer );

        // Blind and buried vias as the layer pair asks, though the test boards have none
        // (trial finding 17: by default, the board's way)
        placer->SetThroughViasOnly( m_throughOnly );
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
        const PNS::BRAID_BUNDLE*         bundle = aPlacer->Bundle();
        const PNS::BRAID_PLACER::LAYERS& layers = aPlacer->BundleLayers();

        BOOST_TEST_MESSAGE( "bundle: " << bundle->Runs().size() << " nets, " << bundle->ViaCount()
                            << " vias, " << bundle->Windows().size() << " stages, "
                            << bundle->Underpasses().size() << " underpasses, "
                            << bundle->Deflections().size() << " detours, "
                            << bundle->Blocked( layers.m_front ).size() << " "
                            << aPlacer->LayerName( layers.m_front ) << " and "
                            << bundle->Blocked( layers.m_other ).size() << " "
                            << aPlacer->LayerName( layers.m_other ) << " blocked spans, pitch "
                            << bundle->Pitch() << ", fits " << bundle->Fits() << "; "
                            << aPlacer->LayerPairText() );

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
            BOOST_TEST_MESSAGE( ( c.m_body ? "body" : c.m_fan ? "fan piece" : "body (hit by a fan piece)" ) << " "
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

        const PNS::SIZES_SETTINGS&       sizes = m_router.Sizes();
        const PNS::BRAID_PLACER::LAYERS& layers = aPlacer->BundleLayers();

        BRAID_QA::DrawBundle( svg, *bundle, layers.m_front, layers.m_other, sizes.TrackWidth(),
                              sizes.ViaDiameter(), sizes.ViaDrill(), 0,
                              m_iface.GetBoardLayerFromPNSLayer( layers.m_front ),
                              m_iface.GetBoardLayerFromPNSLayer( layers.m_other ),
                              aPlacer->LayerPairText().ToStdString() );

        for( const PNS::BRAID_PLACER::COLLISION& c : aPlacer->CollisionList() )
        {
            svg.Circle( ( c.m_seg.A + c.m_seg.B ) / 2, pcbIUScale.mmToIU( 0.5 ), "none", 1.0,
                        c.m_body ? "#ff00ff" : "#7f7f7f", pcbIUScale.mmToIU( 0.05 ) );
        }

        std::ostringstream caption;
        caption << "collisions " << aPlacer->Collisions() << ", body " << aPlacer->BodyCollisions()
                << "; circled: magenta body, grey fan pieces; rebuild " << m_frameMs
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

    /// The routing layer pair band() sets, as the tool does from the frame's; none by default.
    std::optional<std::pair<PCB_LAYER_ID, PCB_LAYER_ID>> m_pair;
    std::optional<bool>                                  m_throughOnly = false;
};


/// The bundle's groups, in bundle nets, are aGroups (any group order, any order inside).
void checkGroups( const PNS::BRAID_PLACER* aPlacer, const std::vector<std::vector<int>>& aGroups )
{
    auto key =
            []( std::vector<std::vector<int>> aRows )
            {
                for( std::vector<int>& row : aRows )
                    std::sort( row.begin(), row.end() );

                std::sort( aRows.begin(), aRows.end() );
                return aRows;
            };

    BOOST_CHECK( key( aPlacer->Bundle()->Plan()->Groups() ) == key( aGroups ) );
}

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

    // Milestone 8: the fans too, nothing at all collides (was 0 before fanout as well)
    BOOST_CHECK_EQUAL( placer->Collisions(), 0 );
    BOOST_CHECK( bundle->FanGaps().empty() );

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
    BOOST_CHECK_EQUAL( bundle->BlockedBothCount(), 0 );
    BOOST_CHECK( bundle->Fits() );
    BOOST_CHECK_EQUAL( placer->BodyCollisions(), 0 );

    // At the track pitch away from its stages the bundle is narrow enough to pass between the
    // holes as drawn (no detour, or a small one); at one via pitch throughout it swings round
    BOOST_TEST_MESSAGE( "detours at the track pitch: " << bundle->Deflections().size() );

    placer->SetUniformPitch( true );
    BOOST_REQUIRE( placer->Bundle() );
    BOOST_CHECK_GE( placer->Bundle()->Deflections().size(), 1 );
    BOOST_CHECK_EQUAL( placer->Bundle()->BlockedBothCount(), 0 );
    placer->SetUniformPitch( false );
    bundle = placer->Bundle();
    BOOST_REQUIRE( bundle );

    // Milestone 8: the straight pieces to the pads collided 8 times; the fans not at all
    BOOST_CHECK_EQUAL( placer->Collisions(), 0 );
    BOOST_CHECK( bundle->FanGaps().empty() );
    BOOST_CHECK( placer->CommitRefusal().IsEmpty() );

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

    // The status says how many nets it connects, first, then that it is being edited
    BOOST_REQUIRE_GE( placer->Status( false ).size(), 2 );
    BOOST_CHECK( placer->Status( false ).front().first == wxT( "Connected" ) );
    BOOST_CHECK( placer->Status( false )[1].first == wxT( "Editing" ) );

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
    BOOST_CHECK_EQUAL( placer->Collisions(), 0 );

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
    BOOST_CHECK_EQUAL( placer->Collisions(), 0 );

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


/**
 * Milestone 5, regrouping: grab a net, build its regroupings, report them.  Returns the index of
 * the first available option other than the current one, or -1.
 */
static int regroupReach( const PNS::BRAID_PLACER* aPlacer )
{
    // As the tool's: within the bundle's width of its spine
    const PNS::BRAID_BUNDLE* bundle = aPlacer->Bundle();

    return KiROUND( bundle->HalfWidth() + bundle->Pitch() / 2.0 );
}


static int listRegroups( PNS::BRAID_PLACER* aPlacer, PNS::NET_HANDLE aNet )
{
    BOOST_REQUIRE( aPlacer->BeginRegroup( aNet ) );
    BOOST_REQUIRE( aPlacer->IsRegrouping() );
    BOOST_CHECK_EQUAL( aPlacer->ChosenRegroup(), 0 );

    const auto& options = aPlacer->RegroupOptions();
    int         pick = -1;

    BOOST_REQUIRE( !options.empty() );
    BOOST_CHECK( options.front().m_regroup.m_kind == PNS::BRAID_PLAN::REGROUP_KIND::CURRENT );
    BOOST_CHECK( options.front().m_available );
    BOOST_CHECK_EQUAL( options.front().m_vias, aPlacer->Bundle()->ViaCount() );

    BOOST_TEST_MESSAGE( "regroup: " << options.size() << " options built in "
                        << aPlacer->LastRegroupMs() << " ms" );

    for( int i = 0; i < (int) options.size(); i++ )
    {
        const auto& o = options[i];

        BOOST_TEST_MESSAGE( "  " << i << " " << PNS::BRAID_PLAN::RegroupName( o.m_regroup.m_kind )
                            << ": plan " << o.m_regroup.m_viaCount << " vias, bundle " << o.m_vias
                            << " vias, " << o.m_stages << " stages, fits " << o.m_fits
                            << ", body collisions " << o.m_bodyCollisions << ", "
                            << ( o.m_available ? std::string( "open" ) : o.m_why.ToStdString() )
                            << ", " << aPlacer->RegroupWords( i ).ToStdString() << ", " << o.m_ms
                            << " ms" );

        if( o.m_available )
            BOOST_CHECK_EQUAL( o.m_bodyCollisions, 0 );

        // Its drop target picks it, when it is open; else the current plan stays
        VECTOR2I drop;

        if( aPlacer->RegroupDropPoint( i, regroupReach( aPlacer ), drop ) )
        {
            BOOST_CHECK_EQUAL( aPlacer->DragRegroupTo( drop, regroupReach( aPlacer ) ),
                               o.m_available ? i : 0 );
            BOOST_CHECK_EQUAL( aPlacer->RegroupHover(), i );
        }
        else
        {
            BOOST_CHECK_MESSAGE( o.m_regroup.m_kind == PNS::BRAID_PLAN::REGROUP_KIND::CURRENT
                                         && o.m_stage < 0,
                                 "option " << i << " has no drop target" );
        }

        if( pick < 0 && i > 0 && o.m_available )
            pick = i;
    }

    // Back to the current plan, as the drag began
    BOOST_REQUIRE( aPlacer->ChooseRegroup( 0 ) );
    return pick;
}


/**
 * Milestone 5: band A, every diving net grabbed in turn and its regroupings listed; the first
 * net with an open regrouping has it chosen: the bundle is the chosen one (its via count the
 * plan's cost, its body clear), the groups are hand-made, and they stay so through a spine
 * edit.  Accepting commits it once.
 */
BOOST_AUTO_TEST_CASE( BandARegroupThenCommit )
{
    setUp();

    PNS::BRAID_PLACER* placer = band( wxT( "J1" ), wxT( "J2" ) );

    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_REQUIRE( placer->IsEditing() );
    BOOST_CHECK( !placer->UsesHandMadeGroups() );

    // The last stage nudged: a regroup of a net not in it keeps its nudge on it
    const int                    lastStage = placer->Bundle()->Plan()->StageCount() - 1;
    const std::vector<int>       lastGroup = placer->Bundle()->Plan()->StageNets( lastStage );
    const double                 nudge = pcbIUScale.mmToIU( 1 );

    BOOST_REQUIRE_GE( lastStage, 1 );
    BOOST_REQUIRE( placer->NudgeStage( lastStage, nudge ) );

    PNS::NET_HANDLE grabbed = nullptr;
    int             pick = -1;

    // A handle on each diving net with an open regrouping, and on no other net
    const std::vector<PNS::BRAID_PLACER::REGROUP_HANDLE> handles = placer->RegroupHandles();
    const std::vector<PNS::NET_HANDLE>                   nets = placer->BundleNets();

    BOOST_CHECK( !handles.empty() );

    for( int n = 0; n < (int) nets.size(); n++ )
    {
        const bool dives = placer->Bundle()->Plan()->Dives( n );
        const bool handled = std::any_of( handles.begin(), handles.end(),
                                          [&]( const auto& h ) { return h.m_net == nets[n]; } );

        BOOST_TEST_MESSAGE( "net " << netName( nets[n] ) << ( dives ? " dives" : " stays up" )
                            << ( handled ? ", handle" : ", no handle" ) );

        if( !dives )
        {
            BOOST_CHECK( !handled );
            continue;
        }

        int open = listRegroups( placer, nets[n] );

        BOOST_CHECK_EQUAL( handled, open > 0 );
        placer->EndRegroup( false );

        if( open > 0 && !grabbed )
            grabbed = nets[n];
    }

    BOOST_REQUIRE_MESSAGE( grabbed, "no diving net of band A has an open regrouping" );

    // Nothing changed by looking: the handles are as they were
    BOOST_CHECK_EQUAL( placer->RegroupHandles().size(), handles.size() );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), 1 );   // the nudge

    pick = listRegroups( placer, grabbed );
    BOOST_REQUIRE_GT( pick, 0 );

    const int  before = placer->Bundle()->ViaCount();
    const auto option = placer->RegroupOptions()[pick];

    for( const auto& o : placer->RegroupOptions() )
    {
        PNS::BRAID_PLAN plan( placer->Bundle()->Plan()->StartOrder(),
                              placer->Bundle()->Plan()->TargetOrder(), {}, o.m_regroup.m_groups );

        for( int k = 0; k < plan.StageCount(); k++ )
        {
            // The nudged group, perhaps joined by the grabbed net (not one of its own)
            const std::vector<int>& nets = plan.StageNets( k );
            bool                    same = nets.size() <= lastGroup.size() + 1;

            for( int net : lastGroup )
                same &= std::find( nets.begin(), nets.end(), net ) != nets.end();

            const double want = same ? nudge : 0.0;
            const double got = k < (int) o.m_nudges.size() ? o.m_nudges[k] : 0.0;

            BOOST_CHECK_EQUAL( got, want );
        }
    }

    BOOST_REQUIRE( placer->ChooseRegroup( pick ) );
    BOOST_CHECK_EQUAL( placer->ChosenRegroup(), pick );
    BOOST_CHECK_EQUAL( placer->Bundle()->ViaCount(), option.m_vias );

    // No underpass on band A: the bundle's via count is the plan's
    BOOST_CHECK( placer->Bundle()->Underpasses().empty() );
    BOOST_CHECK_EQUAL( placer->Bundle()->ViaCount(), option.m_regroup.m_viaCount );
    BOOST_CHECK_EQUAL( placer->BodyCollisions(), 0 );
    BOOST_CHECK( placer->UsesHandMadeGroups() );
    checkGroups( placer, option.m_regroup.m_groups );

    BOOST_TEST_MESSAGE( "chosen: " << placer->PlanText() << ", vias " << before << " -> "
                        << placer->Bundle()->ViaCount() );

    for( const auto& [label, text] : placer->Status() )
        BOOST_TEST_MESSAGE( "status " << label << ": " << text );

    // Back to the current one and forth again: nothing is rebuilt, the same bundles return
    BOOST_REQUIRE( placer->ChooseRegroup( 0 ) );
    BOOST_CHECK_EQUAL( placer->Bundle()->ViaCount(), before );
    BOOST_CHECK( !placer->UsesHandMadeGroups() );
    BOOST_REQUIRE( placer->ChooseRegroup( pick ) );

    // An unavailable option cannot be chosen
    for( int i = 0; i < (int) placer->RegroupOptions().size(); i++ )
    {
        if( !placer->RegroupOptions()[i].m_available )
            BOOST_CHECK( !placer->ChooseRegroup( i ) );
    }

    BOOST_CHECK_EQUAL( placer->ChosenRegroup(), pick );
    placer->EndRegroup( true );
    BOOST_CHECK( !placer->IsRegrouping() );
    BOOST_CHECK( placer->UsesHandMadeGroups() );
    picture( placer );

    // A spine edit keeps the hand-made groups
    const VECTOR2I grab = m_spineStart + ( m_spineEnd - m_spineStart ) * 7 / 8;
    const int      vertex = placer->InsertSpineVertex( grab, pcbIUScale.mmToIU( 1 ) );

    BOOST_REQUIRE_EQUAL( vertex, 1 );
    BOOST_CHECK( placer->MoveSpineVertex( 1, grab + VECTOR2I( 0, pcbIUScale.mmToIU( 0.5 ) ) ) );
    BOOST_REQUIRE( placer->Bundle() );
    BOOST_CHECK( placer->UsesHandMadeGroups() );
    checkGroups( placer, option.m_regroup.m_groups );
    BOOST_CHECK_EQUAL( placer->BodyCollisions(), 0 );

    const int expectedVias = placer->Bundle()->ViaCount();

    BOOST_CHECK( m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    m_router.StopRouting();

    BOOST_CHECK_EQUAL( m_iface.m_commits, 1 );
    BOOST_CHECK_EQUAL( m_iface.m_vias, expectedVias );
}


/**
 * Milestone 5: band B (a full reversal) leaves its diving nets no partner, so a diving net's
 * only option is the current plan; the kept net may dive alone, two vias more.  Chosen, then
 * cancelled (Esc): the plan is back as it was.  Chosen again and kept: committed once.
 */
BOOST_AUTO_TEST_CASE( BandBRegroupKeptNet )
{
    setUp();

    PNS::BRAID_PLACER* placer = band( wxT( "J3" ), wxT( "J4" ) );

    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_REQUIRE( placer->IsEditing() );

    const int       before = placer->Bundle()->ViaCount();
    PNS::NET_HANDLE kept = nullptr;

    // No diving net has anywhere else to go, so none has a handle
    BOOST_CHECK( placer->RegroupHandles().empty() );

    for( int n = 0; n < (int) placer->BundleNets().size(); n++ )
    {
        const PNS::NET_HANDLE net = placer->BundleNets()[n];

        if( placer->Bundle()->Plan()->Dives( n ) )
        {
            listRegroups( placer, net );
            BOOST_CHECK_EQUAL( placer->RegroupOptions().size(), 1 );
            placer->EndRegroup( false );
        }
        else
        {
            BOOST_CHECK( !kept );
            kept = net;
        }
    }

    BOOST_REQUIRE( kept );

    int pick = listRegroups( placer, kept );

    BOOST_REQUIRE_EQUAL( pick, 1 );
    BOOST_CHECK( placer->RegroupOptions()[1].m_regroup.m_kind
                 == PNS::BRAID_PLAN::REGROUP_KIND::ALONE );
    BOOST_CHECK( placer->RegroupOptions()[1].m_dives );
    BOOST_CHECK_EQUAL( placer->RegroupOptions()[1].m_vias, before + 2 );

    // Chosen, then cancelled
    BOOST_REQUIRE( placer->ChooseRegroup( 1 ) );
    BOOST_CHECK_EQUAL( placer->Bundle()->ViaCount(), before + 2 );
    placer->EndRegroup( false );
    BOOST_CHECK_EQUAL( placer->Bundle()->ViaCount(), before );
    BOOST_CHECK( !placer->UsesHandMadeGroups() );

    // Chosen and kept
    BOOST_REQUIRE_EQUAL( listRegroups( placer, kept ), 1 );
    BOOST_REQUIRE( placer->ChooseRegroup( 1 ) );
    placer->EndRegroup( true );
    BOOST_CHECK( placer->UsesHandMadeGroups() );
    BOOST_CHECK_EQUAL( placer->BodyCollisions(), 0 );
    picture( placer );

    // Now it dives, and may go back up: its via is a handle (and others may join its new
    // stage), and dragged off the bundle it stays on F.Cu, two vias fewer
    const auto handles = placer->RegroupHandles();

    BOOST_CHECK( std::any_of( handles.begin(), handles.end(),
                              [&]( const auto& h ) { return h.m_net == kept; } ) );
    BOOST_TEST_MESSAGE( handles.size() << " handles after the kept net dives alone" );
    BOOST_REQUIRE( placer->BeginRegroup( kept ) );

    int surface = -1;

    for( int i = 0; i < (int) placer->RegroupOptions().size(); i++ )
    {
        if( placer->RegroupOptions()[i].m_regroup.m_kind == PNS::BRAID_PLAN::REGROUP_KIND::SURFACE )
            surface = i;
    }

    BOOST_REQUIRE_GE( surface, 0 );
    BOOST_REQUIRE( placer->RegroupOptions()[surface].m_available );

    VECTOR2I off;
    BOOST_REQUIRE( placer->RegroupDropPoint( surface, regroupReach( placer ), off ) );

    double dist = 0.0;
    placer->RegroupBase()->ArclengthAt( off, &dist );
    BOOST_CHECK_GT( dist, regroupReach( placer ) );
    BOOST_CHECK_EQUAL( placer->DragRegroupTo( off, regroupReach( placer ) ), surface );
    BOOST_CHECK_EQUAL( placer->Bundle()->ViaCount(), before );

    // Back over its own stage: as it is
    VECTOR2I own;
    BOOST_REQUIRE( placer->RegroupDropPoint( 0, regroupReach( placer ), own ) );
    BOOST_CHECK_EQUAL( placer->DragRegroupTo( own, regroupReach( placer ) ), 0 );
    BOOST_CHECK_EQUAL( placer->Bundle()->ViaCount(), before + 2 );
    placer->EndRegroup( false );

    const int expectedVias = placer->Bundle()->ViaCount();

    BOOST_CHECK( m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    m_router.StopRouting();

    BOOST_CHECK_EQUAL( m_iface.m_commits, 1 );
    BOOST_CHECK_EQUAL( m_iface.m_vias, expectedVias );
}


/**
 * Milestone 5: hand-made groups made invalid by an edit.  Band A regrouped, then the spine's
 * end turned back on itself (a vertex near the end, the last vertex pulled back behind it):
 * the end pads are read across the reversed direction, the target order flips, the groups no
 * longer fit and the plan falls back to automatic, saying so.  Put back, they return.
 */
BOOST_AUTO_TEST_CASE( BandARegroupInvalidatedByEdit )
{
    setUp();

    PNS::BRAID_PLACER* placer = band( wxT( "J1" ), wxT( "J2" ) );

    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_REQUIRE( placer->IsEditing() );

    bool chosen = false;

    for( const PNS::BRAID_PLACER::REGROUP_HANDLE& handle : placer->RegroupHandles() )
    {
        if( chosen )
            continue;

        int pick = listRegroups( placer, handle.m_net );

        if( pick > 0 && placer->ChooseRegroup( pick ) )
            chosen = true;

        placer->EndRegroup( chosen );
    }

    BOOST_REQUIRE( chosen );
    BOOST_REQUIRE( placer->UsesHandMadeGroups() );

    // The turned-back end longer than the fan's reach: a shorter hook near the pads is room
    // the body is cut back through for its fan (the fan then reads the pads across the way
    // they were drawn to), so it would change nothing
    const VECTOR2I grab = m_spineStart + ( m_spineEnd - m_spineStart ) * 7 / 8;

    BOOST_REQUIRE_EQUAL( placer->InsertSpineVertex( grab, pcbIUScale.mmToIU( 1 ) ), 1 );

    const VECTOR2I end = placer->Spine().back();
    const VECTOR2I back = grab - VECTOR2I( pcbIUScale.mmToIU( 26 ), -pcbIUScale.mmToIU( 6 ) );

    BOOST_CHECK( placer->MoveSpineVertex( 2, back ) );
    BOOST_REQUIRE( placer->Bundle() );
    BOOST_CHECK( !placer->IsBundleStale() );
    BOOST_CHECK( placer->HandMadeGroupsDropped() );
    BOOST_CHECK( !placer->UsesHandMadeGroups() );

    bool said = false;

    for( const auto& [label, text] : placer->Status( false ) )
    {
        BOOST_TEST_MESSAGE( "status " << label << ": " << text );
        said |= label == wxT( "Plan" ) && text.Contains( wxT( "automatic groups" ) );
    }

    BOOST_CHECK( said );

    BOOST_CHECK( placer->MoveSpineVertex( 2, end ) );
    BOOST_CHECK( placer->UsesHandMadeGroups() );
    BOOST_CHECK( !placer->HandMadeGroupsDropped() );

    m_router.AbortPlacement();
    m_router.StopRouting();
    BOOST_CHECK_EQUAL( m_iface.m_commits, 0 );
}


/**
 * Milestone 5: what a regroup drag costs on band A.  At the drag start every option is built
 * (bundle, obstacles and collision count); each frame after only picks one and redraws.
 */
BOOST_AUTO_TEST_CASE( BandARegroupTiming )
{
    using CLOCK = std::chrono::steady_clock;

    setUp();

    PNS::BRAID_PLACER* placer = band( wxT( "J1" ), wxT( "J2" ) );

    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_REQUIRE( placer->IsEditing() );

    double worstStart = 0.0;
    double worstFrame = 0.0;
    double totalFrame = 0.0;
    int    frames = 0;

    CLOCK::time_point h0 = CLOCK::now();
    const int         handles = (int) placer->RegroupHandles().size();
    const double      handleMs = std::chrono::duration<double, std::milli>( CLOCK::now() - h0 ).count();

    h0 = CLOCK::now();
    placer->RegroupHandles();

    const double againMs = std::chrono::duration<double, std::milli>( CLOCK::now() - h0 ).count();

    BOOST_TEST_MESSAGE( "band A regroup handles: " << handles << ", worked out in " << handleMs
                        << " ms, asked again " << againMs << " ms" );

    const std::vector<PNS::NET_HANDLE> nets = placer->BundleNets();

    for( int n = 0; n < (int) nets.size(); n++ )
    {
        BOOST_REQUIRE( placer->BeginRegroup( nets[n] ) );

        const double start = placer->LastRegroupMs();
        const auto   options = placer->RegroupOptions();
        const int    reach = regroupReach( placer );

        worstStart = std::max( worstStart, start );

        BOOST_TEST_MESSAGE( "band A regroup " << netName( nets[n] )
                            << ( placer->Bundle()->Plan()->Dives( n ) ? " (diving)" : " (front)" )
                            << ": " << options.size() << " options, drag start " << start
                            << " ms" );

        // The cursor sweeps over each option's drop target in turn, a frame a step
        std::vector<VECTOR2I> drops;

        for( int i = 0; i < (int) options.size(); i++ )
        {
            VECTOR2I drop;

            if( placer->RegroupDropPoint( i, reach, drop ) )
                drops.push_back( drop );
        }

        if( drops.empty() )
            drops.push_back( placer->Bundle()->PointAt( 0.0 ) );

        for( int k = 0; k < 20; k++ )
        {
            const VECTOR2I p = drops[k % drops.size()] + VECTOR2I( pcbIUScale.mmToIU( 0.01 * k ), 0 );

            CLOCK::time_point t0 = CLOCK::now();

            BOOST_REQUIRE_GE( placer->DragRegroupTo( p, reach ), 0 );
            BOOST_REQUIRE( m_router.Move( p, nullptr ) );

            double ms = std::chrono::duration<double, std::milli>( CLOCK::now() - t0 ).count();

            worstFrame = std::max( worstFrame, ms );
            totalFrame += ms;
            frames++;
        }

        placer->EndRegroup( false );
    }

    BOOST_TEST_MESSAGE( "band A regroup: drag start worst " << worstStart << " ms; frame mean "
                        << totalFrame / frames << " ms, worst " << worstFrame << " ms over "
                        << frames << " frames" );

    BOOST_CHECK_LT( worstFrame, 16.0 );

    m_router.AbortPlacement();
    m_router.StopRouting();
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

    // Milestone 8: the straight pieces to the pads collided twice; the fans not at all.  The
    // net of the last stage lands on the through-hole header on B.Cu, saving its last via.
    BOOST_CHECK_EQUAL( placer->Collisions(), 0 );
    BOOST_CHECK( bundle->FanGaps().empty() );
    BOOST_CHECK_GE( bundle->ViasSaved(), 1 );

    std::set<int> header;

    for( const PNS::BRAID_BUNDLE::RUN& run : bundle->Runs() )
        header.insert( run.m_net );

    BOOST_CHECK_EQUAL( bundle->ViaCount(), bundle->Plan()->ViaCount( header ) );

    m_router.StopRouting();
}


/**
 * The edit history on band B: a point added, moved, dragged (one step for every frame of the
 * drag), a stage slid and a point removed are a step each; a step that changes nothing is
 * none, and a cancelled one puts back what was there.  Undo walks back to the bundle editing
 * began with, redo forward to the last, each step showing the very bundle it showed before; a
 * new edit after undo drops what could have been redone.
 */
/**
 * The lane gap, set while editing: the bundle rebuilds at once, wider on plain stretches, and
 * the change is one step in the edit history.
 */
BOOST_AUTO_TEST_CASE( BandBLaneGapIsOneEditStep )
{
    setUp();

    PNS::BRAID_PLACER* placer = band( wxT( "J3" ), wxT( "J4" ) );

    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_REQUIRE( placer->IsEditing() );
    BOOST_REQUIRE( placer->Bundle() );

    const PNS::BRAID_BUNDLE* before = placer->Bundle();
    const int                tight = before->TightPitch();
    const int                steps = placer->UndoSteps();
    const int                gap = pcbIUScale.mmToIU( 0.4 );

    BOOST_CHECK_EQUAL( placer->LaneGap(), 0 );
    BOOST_REQUIRE( placer->SetLaneGap( gap ) );
    BOOST_CHECK( !placer->SetLaneGap( gap ) );
    BOOST_REQUIRE( placer->Bundle() );
    BOOST_CHECK_EQUAL( placer->Bundle()->LaneGap(), gap );
    BOOST_CHECK_GT( placer->Bundle()->TightPitch(), tight );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), steps + 1 );

    bool said = false;

    for( const auto& [label, text] : placer->Status() )
        said |= label == wxT( "Spacing" ) && text.Contains( wxT( "0.400" ) );

    BOOST_CHECK( said );

    // Undone: the gap and the very bundle it showed come back
    BOOST_REQUIRE( placer->UndoEdit() );
    BOOST_CHECK_EQUAL( placer->LaneGap(), 0 );
    BOOST_REQUIRE( placer->Bundle() );
    BOOST_CHECK_EQUAL( placer->Bundle()->TightPitch(), tight );

    BOOST_REQUIRE( placer->RedoEdit() );
    BOOST_CHECK_EQUAL( placer->LaneGap(), gap );
    BOOST_CHECK_EQUAL( placer->Bundle()->LaneGap(), gap );

    // Below the clearance: raised, and the status says so
    BOOST_REQUIRE( placer->SetLaneGap( pcbIUScale.mmToIU( 0.05 ) ) );
    BOOST_CHECK( placer->Bundle()->LaneGapRaised() );

    said = false;

    for( const auto& [label, text] : placer->Status() )
        said |= label == wxT( "Spacing" ) && text.Contains( wxT( "below the clearance" ) );

    BOOST_CHECK( said );

    m_router.StopRouting();
    BOOST_CHECK_EQUAL( m_iface.m_commits, 0 );
}


/**
 * The bundle's own spacing at the sizes it uses: neighbouring tracks of other nets on a layer at
 * least a track width plus the clearance apart (centre to centre), vias a via's and a track's half
 * width plus the clearance from other nets' tracks.  Returns the violations; aWhy says the first.
 */
static int braidSpacingViolations( const PNS::BRAID_PLACER* aPlacer, std::string& aWhy )
{
    const PNS::BRAID_BUNDLE* bundle = aPlacer->Bundle();

    if( !bundle )
        return 0;

    // A nanometre or two of rounding to the grid is no violation
    const int slack = 2;
    const int trackGap = aPlacer->TrackWidth() + aPlacer->Clearance() - slack;
    const int viaTrackGap = aPlacer->ViaDiameter() / 2 + aPlacer->TrackWidth() / 2
                            + aPlacer->Clearance() - slack;

    struct LAID
    {
        int              m_net;
        int              m_layer;
        BRAID_QA::STROKE m_stroke;   ///< A segment or an arc, as committed.
    };

    std::vector<LAID>                     segs;
    std::vector<std::pair<int, VECTOR2I>> vias;

    for( const PNS::BRAID_BUNDLE::RUN& run : bundle->Runs() )
    {
        for( const PNS::BRAID_BUNDLE::PIECE& piece : run.m_pieces )
        {
            if( piece.m_kind == PNS::BRAID_BUNDLE::PIECE_KIND::VIA )
                vias.emplace_back( run.m_net, piece.m_pos );
            else
                for( const BRAID_QA::STROKE& stroke : BRAID_QA::Strokes( piece.m_line ) )
                    segs.push_back( { run.m_net, piece.m_layer, stroke } );
        }
    }

    int                count = 0;
    std::ostringstream why;

    for( size_t i = 0; i < segs.size(); i++ )
    {
        for( size_t j = i + 1; j < segs.size(); j++ )
        {
            if( segs[i].m_net == segs[j].m_net || segs[i].m_layer != segs[j].m_layer )
                continue;

            if( int d = KiROUND( BRAID_QA::Distance( segs[i].m_stroke, segs[j].m_stroke ) );
                d < trackGap && count++ == 0 )
                why << "nets " << segs[i].m_net << "/" << segs[j].m_net << " " << d << " apart";
        }
    }

    for( const auto& [net, pos] : vias )
    {
        for( const LAID& seg : segs )
        {
            if( seg.m_net != net && BRAID_QA::Distance( seg.m_stroke, pos ) < viaTrackGap
                && count++ == 0 )
                why << "via of net " << net << " at " << pos << " near net " << seg.m_net;
        }
    }

    aWhy = why.str();
    return count;
}


/// A status line with label aLabel says aText.
static bool braidStatusSays( const PNS::BRAID_PLACER* aPlacer, const wxString& aLabel,
                             const wxString& aText )
{
    for( const auto& [label, text] : aPlacer->Status( false ) )
    {
        if( label == aLabel && text.Contains( aText ) )
            return true;
    }

    return false;
}


/**
 * The track width, set while editing: a wider track gives a wider bundle on the plain stretches,
 * its own spacing kept; one edit step, undone and redone as one; never below the rules' minimum
 * (the board's, raised here), the status saying so.
 */
BOOST_AUTO_TEST_CASE( BandBTrackWidthIsOneEditStep )
{
    setUp();

    // A board minimum to clamp at (the net class's rule carries the board's minimum as it was
    // when the rules were compiled, so the floor is the larger of the two)
    m_board->GetDesignSettings().m_TrackMinWidth = pcbIUScale.mmToIU( 0.12 );

    PNS::BRAID_PLACER* placer = band( wxT( "J3" ), wxT( "J4" ) );

    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_REQUIRE( placer->IsEditing() );
    BOOST_REQUIRE( placer->Bundle() );

    const int    width = placer->TrackWidth();
    const double tightWidth = placer->Bundle()->TightWidth();
    const int    tight = placer->Bundle()->TightPitch();
    const int    steps = placer->UndoSteps();
    const int    wider = width + pcbIUScale.mmToIU( 0.1 );
    std::string  why;

    BOOST_CHECK_EQUAL( placer->TrackWidthAsked(), 0 );
    BOOST_CHECK_EQUAL( width, m_router.Sizes().TrackWidth() );
    BOOST_CHECK_GE( placer->MinTrackWidth(), pcbIUScale.mmToIU( 0.12 ) );

    BOOST_REQUIRE( placer->SetTrackWidth( wider ) );
    BOOST_CHECK( !placer->SetTrackWidth( wider ) );
    BOOST_REQUIRE( placer->Bundle() );
    BOOST_CHECK_EQUAL( placer->TrackWidth(), wider );
    BOOST_CHECK_EQUAL( placer->Bundle()->TightPitch(), tight + ( wider - width ) );
    BOOST_CHECK_GT( placer->Bundle()->TightWidth(), tightWidth );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), steps + 1 );
    BOOST_CHECK_MESSAGE( braidSpacingViolations( placer, why ) == 0, why );
    BOOST_CHECK( braidStatusSays( placer, wxT( "Sizes" ), wxT( "tracks 0." ) ) );

    BOOST_TEST_MESSAGE( "track width " << width << " -> " << wider << ": tight width "
                        << tightWidth << " -> " << placer->Bundle()->TightWidth() );

    // The tracks committed would be as wide: the preview's lines are
    for( const PNS::ITEM* item : placer->Traces().CItems() )
    {
        if( const PNS::LINE* line = dynamic_cast<const PNS::LINE*>( item ) )
            BOOST_CHECK_EQUAL( line->Width(), wider );
    }

    BOOST_REQUIRE( placer->UndoEdit() );
    BOOST_CHECK_EQUAL( placer->TrackWidthAsked(), 0 );
    BOOST_CHECK_EQUAL( placer->TrackWidth(), width );
    BOOST_CHECK_EQUAL( placer->Bundle()->TightPitch(), tight );

    BOOST_REQUIRE( placer->RedoEdit() );
    BOOST_CHECK_EQUAL( placer->TrackWidth(), wider );
    BOOST_CHECK_EQUAL( placer->Bundle()->TightPitch(), tight + ( wider - width ) );

    // Below the rules' minimum: raised to it, and the status says so
    BOOST_REQUIRE( placer->SetTrackWidth( pcbIUScale.mmToIU( 0.05 ) ) );
    BOOST_CHECK_EQUAL( placer->TrackWidth(), placer->MinTrackWidth() );
    BOOST_CHECK( braidStatusSays( placer, wxT( "Sizes" ), wxT( "0.050 mm asked: the rules' "
                                                               "minimum is" ) ) );
    BOOST_CHECK_MESSAGE( braidSpacingViolations( placer, why ) == 0, why );

    // Back to the net class's
    BOOST_REQUIRE( placer->SetTrackWidth( 0 ) );
    BOOST_CHECK_EQUAL( placer->TrackWidth(), width );

    m_router.StopRouting();
    BOOST_CHECK_EQUAL( m_iface.m_commits, 0 );
}


/**
 * The via size and drill: a larger via spreads the lanes further at the vias (the spread pitch
 * follows the diameter) and leaves the plain stretches alone; one edit step each; the drill is
 * never below the rules' minimum, nor the diameter below the drill and the least annular ring.
 */
BOOST_AUTO_TEST_CASE( BandBViaSizeMovesSpreadPitch )
{
    setUp();

    BOARD_DESIGN_SETTINGS& bds = m_board->GetDesignSettings();
    bds.m_ViasMinSize = pcbIUScale.mmToIU( 0.45 );
    bds.m_MinThroughDrill = pcbIUScale.mmToIU( 0.25 );
    bds.m_ViasMinAnnularWidth = pcbIUScale.mmToIU( 0.1 );

    PNS::BRAID_PLACER* placer = band( wxT( "J3" ), wxT( "J4" ) );

    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_REQUIRE( placer->IsEditing() );
    BOOST_REQUIRE( placer->Bundle() );
    BOOST_REQUIRE_GT( placer->Bundle()->ViaCount(), 0 );
    BOOST_REQUIRE( !placer->Bundle()->Spreads().empty() );

    const int   diameter = placer->ViaDiameter();
    const int   drill = placer->ViaDrill();
    const int   pitch = placer->Bundle()->Pitch();
    const int   tight = placer->Bundle()->TightPitch();
    const int   steps = placer->UndoSteps();
    const int   larger = diameter + pcbIUScale.mmToIU( 0.2 );
    std::string why;

    BOOST_CHECK_EQUAL( diameter, m_router.Sizes().ViaDiameter() );
    BOOST_CHECK_GE( placer->MinViaDiameter(), pcbIUScale.mmToIU( 0.45 ) );
    BOOST_CHECK_GE( placer->MinViaDrill(), pcbIUScale.mmToIU( 0.25 ) );

    BOOST_REQUIRE( placer->SetViaDiameter( larger ) );
    BOOST_REQUIRE( placer->Bundle() );
    BOOST_CHECK_EQUAL( placer->ViaDiameter(), larger );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), steps + 1 );
    BOOST_CHECK_EQUAL( placer->Bundle()->TightPitch(), tight );
    BOOST_CHECK_GE( placer->Bundle()->Pitch(), pitch + pcbIUScale.mmToIU( 0.2 ) - 2 );
    BOOST_CHECK_MESSAGE( braidSpacingViolations( placer, why ) == 0, why );

    BOOST_TEST_MESSAGE( "via " << diameter << " -> " << larger << ": spread pitch " << pitch
                        << " -> " << placer->Bundle()->Pitch() );

    for( const PNS::ITEM* item : placer->Traces().CItems() )
    {
        const PNS::LINE* line = dynamic_cast<const PNS::LINE*>( item );

        if( line && line->EndsWithVia() )
            BOOST_CHECK_EQUAL( line->Via().Diameter( line->Via().Layers().Start() ), larger );
    }

    BOOST_REQUIRE( placer->UndoEdit() );
    BOOST_CHECK_EQUAL( placer->ViaDiameter(), diameter );
    BOOST_CHECK_EQUAL( placer->Bundle()->Pitch(), pitch );

    BOOST_REQUIRE( placer->RedoEdit() );
    BOOST_CHECK_EQUAL( placer->ViaDiameter(), larger );

    // The drill: one step, clamped at the rules' minimum
    BOOST_REQUIRE( placer->SetViaDrill( drill + pcbIUScale.mmToIU( 0.05 ) ) );
    BOOST_CHECK_EQUAL( placer->ViaDrill(), drill + pcbIUScale.mmToIU( 0.05 ) );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), steps + 2 );

    BOOST_REQUIRE( placer->SetViaDrill( pcbIUScale.mmToIU( 0.1 ) ) );
    BOOST_CHECK_EQUAL( placer->ViaDrill(), placer->MinViaDrill() );
    BOOST_CHECK( braidStatusSays( placer, wxT( "Sizes" ), wxT( "drill 0.100 mm asked" ) ) );

    // The diameter: never below the rules' minimum, nor the drill and its ring
    BOOST_REQUIRE( placer->SetViaDiameter( pcbIUScale.mmToIU( 0.3 ) ) );
    BOOST_CHECK_EQUAL( placer->ViaDiameter(),
                       std::max( placer->MinViaDiameter(),
                                 placer->ViaDrill() + pcbIUScale.mmToIU( 0.2 ) ) );
    BOOST_CHECK( braidStatusSays( placer, wxT( "Sizes" ), wxT( "size 0.300 mm asked" ) ) );

    BOOST_REQUIRE( placer->SetViaDrill( pcbIUScale.mmToIU( 0.4 ) ) );
    BOOST_CHECK_EQUAL( placer->ViaDiameter(),
                       std::max( placer->MinViaDiameter(), pcbIUScale.mmToIU( 0.6 ) ) );
    BOOST_CHECK_MESSAGE( braidSpacingViolations( placer, why ) == 0, why );

    m_router.StopRouting();
    BOOST_CHECK_EQUAL( m_iface.m_commits, 0 );
}


/**
 * The ramp slope: gentler spreads take longer ramps; one edit step; clamped to what the placer
 * takes, the status saying so.  One pitch throughout: one edit step too, no spreads.
 */
BOOST_AUTO_TEST_CASE( BandBRampSlopeChangesRampLength )
{
    setUp();

    PNS::BRAID_PLACER* placer = band( wxT( "J3" ), wxT( "J4" ) );

    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_REQUIRE( placer->IsEditing() );
    BOOST_REQUIRE( placer->Bundle() );
    BOOST_REQUIRE( !placer->Bundle()->Spreads().empty() );

    const double ramp = placer->Bundle()->RampLength();
    const int    steps = placer->UndoSteps();
    std::string  why;

    BOOST_CHECK_EQUAL( placer->RampSlope(), 1.0 );
    BOOST_REQUIRE_GT( ramp, 0.0 );

    BOOST_REQUIRE( placer->SetRampSlope( 0.25 ) );
    BOOST_REQUIRE( placer->Bundle() );
    BOOST_CHECK_EQUAL( placer->RampSlope(), 0.25 );
    BOOST_CHECK_GT( placer->Bundle()->RampLength(), ramp );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), steps + 1 );
    BOOST_CHECK_MESSAGE( braidSpacingViolations( placer, why ) == 0, why );
    BOOST_CHECK( braidStatusSays( placer, wxT( "Sizes" ), wxT( "spreads at 14 degrees" ) ) );

    BOOST_TEST_MESSAGE( "ramp slope 1 -> 0.25: ramp " << ramp << " -> "
                        << placer->Bundle()->RampLength() );

    BOOST_REQUIRE( placer->UndoEdit() );
    BOOST_CHECK_EQUAL( placer->RampSlope(), 1.0 );
    BOOST_CHECK_EQUAL( placer->Bundle()->RampLength(), ramp );

    // Steeper than the placer takes: clamped, and said
    BOOST_REQUIRE( placer->SetRampSlope( 5.0 ) );
    BOOST_CHECK_EQUAL( placer->RampSlope(), PNS::BRAID_PLACER::MAX_RAMP_SLOPE );
    BOOST_CHECK( braidStatusSays( placer, wxT( "Sizes" ), wxT( "(clamped)" ) ) );

    // One pitch throughout: one step, no spreads
    const int before = placer->UndoSteps();

    BOOST_REQUIRE( placer->SetUniformPitch( true ) );
    BOOST_CHECK( !placer->SetUniformPitch( true ) );
    BOOST_CHECK( placer->Bundle()->UniformPitch() );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), before + 1 );
    BOOST_REQUIRE( placer->UndoEdit() );
    BOOST_CHECK( !placer->UniformPitch() );
    BOOST_CHECK( !placer->Bundle()->UniformPitch() );

    m_router.StopRouting();
    BOOST_CHECK_EQUAL( m_iface.m_commits, 0 );
}


/**
 * The braid settings round-trip through the project file: set, saved with the project, loaded
 * again into a fresh project; and a new bundle starts from them (ApplyTo()), the values it is
 * asked for read back (TakeFrom()).
 */
BOOST_AUTO_TEST_CASE( BraidSettingsRoundTripThroughProject )
{
    wxFileName dir( wxFileName::CreateTempFileName( wxT( "braid_settings" ) ) );
    wxRemoveFile( dir.GetFullPath() );
    dir.AssignDir( dir.GetFullPath() );
    BOOST_REQUIRE( wxFileName::Mkdir( dir.GetPath(), wxS_DIR_DEFAULT, wxPATH_MKDIR_FULL ) );

    wxFileName pro( dir.GetPath(), wxT( "braid_settings.kicad_pro" ) );

    // A project file as a new project has it
    {
        wxFFile file( pro.GetFullPath(), wxT( "w" ) );
        BOOST_REQUIRE( file.IsOpened() );
        file.Write( wxT( "{ \"meta\": { \"filename\": \"braid_settings.kicad_pro\", "
                         "\"version\": 1 } }\n" ) );
    }

    {
        SETTINGS_MANAGER manager;
        BOOST_REQUIRE( manager.LoadProject( pro.GetFullPath() ) );

        BRAID_SETTINGS settings( &manager.Prj().GetProjectFile() );
        BOOST_CHECK_EQUAL( settings.m_laneGap, 0.0 );
        BOOST_CHECK_EQUAL( settings.m_rampSlope, 1.0 );

        settings.m_laneGap = 0.3;
        settings.m_trackWidth = 0.18;
        settings.m_viaDiameter = 0.55;
        settings.m_viaDrill = 0.28;
        settings.m_rampSlope = 0.4;
        settings.m_uniformPitch = true;

        BOOST_REQUIRE( manager.SaveProject() );
        BOOST_REQUIRE( manager.UnloadProject( &manager.Prj(), false ) );
    }

    BOOST_REQUIRE( pro.FileExists() );

    {
        SETTINGS_MANAGER manager;
        BOOST_REQUIRE( manager.LoadProject( pro.GetFullPath() ) );

        BRAID_SETTINGS settings( &manager.Prj().GetProjectFile() );
        BOOST_CHECK_CLOSE( settings.m_laneGap, 0.3, 1e-9 );
        BOOST_CHECK_CLOSE( settings.m_trackWidth, 0.18, 1e-9 );
        BOOST_CHECK_CLOSE( settings.m_viaDiameter, 0.55, 1e-9 );
        BOOST_CHECK_CLOSE( settings.m_viaDrill, 0.28, 1e-9 );
        BOOST_CHECK_CLOSE( settings.m_rampSlope, 0.4, 1e-9 );
        BOOST_CHECK( settings.m_uniformPitch );

        BOOST_REQUIRE( manager.UnloadProject( &manager.Prj(), false ) );
    }

    wxFileName::Rmdir( dir.GetPath(), wxPATH_RMDIR_RECURSIVE );

    // A new bundle starts from them
    setUp();

    PNS::BRAID_PLACER* placer = band( wxT( "J3" ), wxT( "J4" ) );
    BRAID_SETTINGS     settings( nullptr );

    settings.m_laneGap = 0.3;
    settings.m_trackWidth = 0.25;
    settings.m_rampSlope = 0.4;
    settings.ApplyTo( *placer );

    BOOST_REQUIRE( placer->Bundle() );
    BOOST_CHECK_EQUAL( placer->LaneGap(), pcbIUScale.mmToIU( 0.3 ) );
    BOOST_CHECK_EQUAL( placer->TrackWidth(), pcbIUScale.mmToIU( 0.25 ) );
    BOOST_CHECK_EQUAL( placer->Bundle()->LaneGap(), pcbIUScale.mmToIU( 0.3 ) );
    BOOST_CHECK_EQUAL( placer->RampSlope(), 0.4 );

    BRAID_SETTINGS back( nullptr );
    BOOST_CHECK( back.TakeFrom( *placer ) );
    BOOST_CHECK( back == settings );
    BOOST_CHECK( !back.TakeFrom( *placer ) );

    m_router.StopRouting();
}


/**
 * The braid panel shows what changes the look (BraidParamShown()): the parameters hidden from it
 * are the engine's tuning, each still saved with the project under its own key, through a
 * save and a load; RouteShowAllOptions (aShowAll) shows them all.
 */
BOOST_AUTO_TEST_CASE( PanelShowsTheLook )
{
    const std::vector<BRAID_PARAM>& params = BraidParams();
    std::vector<std::string>        shown;
    std::vector<std::string>        hidden;

    for( const BRAID_PARAM& param : params )
    {
        BOOST_CHECK( BraidParamShown( param, true ) );
        ( BraidParamShown( param, false ) ? shown : hidden ).push_back( param.m_key );
    }

    const std::vector<std::string> expectShown = {
        "lane_gap",        "track_width",   "ramp_slope",   "bend_radius", "arcs",
        "crossing_length", "other_layer",   "layer_change", "uniform_pitch",
        "fan_style",       "fan_stagger",   "fan_handle",   "via_fan",     "peel_offs",
        "peel_length" };

    BOOST_CHECK_EQUAL_COLLECTIONS( shown.begin(), shown.end(), expectShown.begin(),
                                   expectShown.end() );
    BOOST_CHECK_EQUAL( hidden.size(), 19 );

    // The hidden ones round-trip through the project file, as set
    wxFileName dir( wxFileName::CreateTempFileName( wxT( "braid_hidden" ) ) );
    wxRemoveFile( dir.GetFullPath() );
    dir.AssignDir( dir.GetFullPath() );
    BOOST_REQUIRE( wxFileName::Mkdir( dir.GetPath(), wxS_DIR_DEFAULT, wxPATH_MKDIR_FULL ) );

    wxFileName pro( dir.GetPath(), wxT( "braid_hidden.kicad_pro" ) );

    {
        wxFFile file( pro.GetFullPath(), wxT( "w" ) );
        BOOST_REQUIRE( file.IsOpened() );
        file.Write( wxT( "{ \"meta\": { \"filename\": \"braid_hidden.kicad_pro\", "
                         "\"version\": 1 } }\n" ) );
    }

    BRAID_SETTINGS set( nullptr );

    set.m_viaDiameter = 0.55;
    set.m_viaDrill = 0.28;
    set.m_crossingLead = 0.7;
    set.m_commitLeftOut = !set.m_commitLeftOut;
    set.m_throughViasOnly = 1;
    set.m_fanMinRadius = 0.9;
    set.m_fanPadRun = 0.4;
    set.m_viaFanRows = 3;
    set.m_viaFanMargin = 0.05;
    set.m_viaFanShifts = 5;
    set.m_viaFanCandidates = 3;
    set.m_escapeSpots = 4;
    set.m_viaInPad = !set.m_viaInPad;
    set.m_facingRows = !set.m_facingRows;
    set.m_narrowing = 1;
    set.m_destinationReach = 20.0;
    set.m_rowAlongside = !set.m_rowAlongside;
    set.m_rowPads = 5;
    set.m_rowAngle = 20.0;

    {
        SETTINGS_MANAGER manager;
        BOOST_REQUIRE( manager.LoadProject( pro.GetFullPath() ) );

        BRAID_SETTINGS settings( &manager.Prj().GetProjectFile() );
        BRAID_SETTINGS dflt( nullptr );

        BOOST_CHECK( settings == dflt );

        settings.m_viaDiameter = set.m_viaDiameter;
        settings.m_viaDrill = set.m_viaDrill;
        settings.m_crossingLead = set.m_crossingLead;
        settings.m_commitLeftOut = set.m_commitLeftOut;
        settings.m_throughViasOnly = set.m_throughViasOnly;
        settings.m_fanMinRadius = set.m_fanMinRadius;
        settings.m_fanPadRun = set.m_fanPadRun;
        settings.m_viaFanRows = set.m_viaFanRows;
        settings.m_viaFanMargin = set.m_viaFanMargin;
        settings.m_viaFanShifts = set.m_viaFanShifts;
        settings.m_viaFanCandidates = set.m_viaFanCandidates;
        settings.m_escapeSpots = set.m_escapeSpots;
        settings.m_viaInPad = set.m_viaInPad;
        settings.m_facingRows = set.m_facingRows;
        settings.m_narrowing = set.m_narrowing;
        settings.m_destinationReach = set.m_destinationReach;
        settings.m_rowAlongside = set.m_rowAlongside;
        settings.m_rowPads = set.m_rowPads;
        settings.m_rowAngle = set.m_rowAngle;

        BOOST_REQUIRE( manager.SaveProject() );
        BOOST_REQUIRE( manager.UnloadProject( &manager.Prj(), false ) );
    }

    {
        SETTINGS_MANAGER manager;
        BOOST_REQUIRE( manager.LoadProject( pro.GetFullPath() ) );

        BRAID_SETTINGS settings( &manager.Prj().GetProjectFile() );

        BOOST_CHECK( settings == set );
        BOOST_REQUIRE( manager.UnloadProject( &manager.Prj(), false ) );
    }

    wxFileName::Rmdir( dir.GetPath(), wxPATH_RMDIR_RECURSIVE );
}


BOOST_AUTO_TEST_CASE( BandBEditHistory )
{
    setUp();

    PNS::BRAID_PLACER* placer = band( wxT( "J3" ), wxT( "J4" ) );

    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_REQUIRE( placer->IsEditing() );

    struct SNAP
    {
        std::vector<VECTOR2I>    m_spine;
        std::vector<double>      m_nudges;
        const PNS::BRAID_BUNDLE* m_bundle;
        std::vector<VECTOR2I>    m_rounded;
        int                      m_vias;
        int                      m_lines;
    };

    auto snap =
            [&]()
            {
                return SNAP{ placer->Spine(), placer->StageNudges(), placer->Bundle(),
                             placer->Bundle()->RoundedSpine(), placer->Bundle()->ViaCount(),
                             placer->Traces().Size() };
            };

    auto same =
            [&]( const SNAP& aSnap, const std::string& aWhat )
            {
                BOOST_TEST_CONTEXT( aWhat )
                {
                    BOOST_CHECK( placer->Spine() == aSnap.m_spine );
                    BOOST_CHECK( placer->StageNudges() == aSnap.m_nudges );
                    BOOST_REQUIRE( placer->Bundle() );
                    BOOST_CHECK( placer->Bundle() == aSnap.m_bundle );
                    BOOST_CHECK( placer->Bundle()->RoundedSpine() == aSnap.m_rounded );
                    BOOST_CHECK_EQUAL( placer->Bundle()->ViaCount(), aSnap.m_vias );
                    BOOST_CHECK_EQUAL( placer->Traces().Size(), aSnap.m_lines );
                }
            };

    std::vector<SNAP> states = { snap() };

    BOOST_CHECK_EQUAL( placer->UndoSteps(), 0 );
    BOOST_CHECK( !placer->UndoEdit() );

    const VECTOR2I grab = m_spineStart + ( m_spineEnd - m_spineStart ) * 7 / 8;
    const int      mm1 = pcbIUScale.mmToIU( 1 );

    // A point added
    BOOST_REQUIRE_EQUAL( placer->InsertSpineVertex( grab, mm1 ), 1 );
    states.push_back( snap() );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), 1 );

    // Moved
    BOOST_REQUIRE( placer->MoveSpineVertex( 1, grab + VECTOR2I( 0, pcbIUScale.mmToIU( 0.5 ) ) ) );
    states.push_back( snap() );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), 2 );

    // Dragged: every frame of it one step
    BOOST_REQUIRE( placer->BeginEditStep() );
    BOOST_CHECK( !placer->BeginEditStep() );

    for( int k = 1; k <= 5; k++ )
    {
        BOOST_REQUIRE( placer->MoveSpineVertex(
                1, grab + VECTOR2I( 0, pcbIUScale.mmToIU( 0.5 + 0.1 * k ) ) ) );
    }

    // No undo while the drag is under way
    BOOST_CHECK( !placer->UndoEdit() );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), 2 );
    BOOST_CHECK( placer->EndEditStep() );
    states.push_back( snap() );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), 3 );

    // A stage slid
    const int stages = (int) placer->Bundle()->Windows().size();

    BOOST_REQUIRE_GT( stages, 0 );
    BOOST_REQUIRE( placer->NudgeStage( stages - 1, mm1 ) );
    states.push_back( snap() );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), 4 );

    // A point removed
    BOOST_REQUIRE( placer->RemoveSpineVertex( 1 ) );
    states.push_back( snap() );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), 5 );

    // A step that changes nothing is none; a cancelled one puts everything back
    BOOST_REQUIRE( placer->BeginEditStep() );
    BOOST_CHECK( !placer->EndEditStep() );

    BOOST_REQUIRE( placer->BeginEditStep() );
    BOOST_REQUIRE_EQUAL( placer->InsertSpineVertex( grab, mm1 ), 1 );
    BOOST_REQUIRE( placer->MoveSpineVertex( 1, grab + VECTOR2I( 0, mm1 ) ) );
    placer->CancelEditStep();
    BOOST_CHECK( !placer->IsEditStepOpen() );
    same( states.back(), "after a cancelled step" );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), 5 );
    BOOST_CHECK_EQUAL( placer->RedoSteps(), 0 );

    // Undo to the start, each step the bundle it was
    for( int i = (int) states.size() - 1; i > 0; i-- )
    {
        BOOST_REQUIRE( placer->UndoEdit() );
        same( states[i - 1], "undo to state " + std::to_string( i - 1 ) );
    }

    BOOST_CHECK( !placer->UndoEdit() );
    BOOST_CHECK_EQUAL( placer->RedoSteps(), 5 );

    // Redo to the end
    for( int i = 1; i < (int) states.size(); i++ )
    {
        BOOST_REQUIRE( placer->RedoEdit() );
        same( states[i], "redo to state " + std::to_string( i ) );
    }

    BOOST_CHECK( !placer->RedoEdit() );

    // Back two, then a new edit: what could have been redone is gone
    BOOST_REQUIRE( placer->UndoEdit() );
    BOOST_REQUIRE( placer->UndoEdit() );
    same( states[3], "two back" );
    BOOST_CHECK_EQUAL( placer->RedoSteps(), 2 );
    BOOST_REQUIRE( placer->MoveSpineVertex( 1, grab + VECTOR2I( 0, pcbIUScale.mmToIU( 0.2 ) ) ) );
    BOOST_CHECK_EQUAL( placer->RedoSteps(), 0 );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), 4 );
    BOOST_CHECK( !placer->RedoEdit() );

    BOOST_REQUIRE( placer->UndoEdit() );
    same( states[3], "the new edit undone" );

    // Accept: one commit, the bundle as it stands
    const int expectedVias = placer->Bundle()->ViaCount();

    BOOST_CHECK( m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    m_router.StopRouting();

    BOOST_CHECK_EQUAL( m_iface.m_commits, 1 );
    BOOST_CHECK_EQUAL( m_iface.m_vias, expectedVias );
}


/**
 * Regroup by drop target on band A: for every handle's net, each option's target (another
 * stage to join, open bundle for a stage of its own, off the bundle to stay on F.Cu) picks
 * that option when it is open, and the current plan when it is not; the bundle shown has the
 * option's vias, which are the plan's (band A has no underpass), and the status says it in
 * words.  A kept regroup is one undo step; a cancelled one leaves nothing.
 */
BOOST_AUTO_TEST_CASE( BandARegroupByTarget )
{
    setUp();

    PNS::BRAID_PLACER* placer = band( wxT( "J1" ), wxT( "J2" ) );

    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_REQUIRE( placer->IsEditing() );
    BOOST_REQUIRE( placer->Bundle()->Underpasses().empty() );

    const int  before = placer->Bundle()->ViaCount();
    const auto handles = placer->RegroupHandles();

    BOOST_REQUIRE( !handles.empty() );

    std::map<PNS::BRAID_PLAN::REGROUP_KIND, int> reached;
    PNS::NET_HANDLE                              keepNet = nullptr;
    int                                          keepOption = -1;

    for( const PNS::BRAID_PLACER::REGROUP_HANDLE& handle : handles )
    {
        BOOST_REQUIRE( placer->BeginRegroup( handle.m_net ) );

        const PNS::BRAID_BUNDLE* base = placer->RegroupBase();
        const int                reach = regroupReach( placer );
        const auto&              options = placer->RegroupOptions();

        BOOST_REQUIRE( base );
        BOOST_CHECK( placer->RegroupHandles().empty() );   // none while one is in hand

        for( int i = 0; i < (int) options.size(); i++ )
        {
            const auto& o = options[i];
            VECTOR2I    drop;

            if( !placer->RegroupDropPoint( i, reach, drop ) )
                continue;

            BOOST_TEST_CONTEXT( netName( handle.m_net ) << " option " << i << " ("
                                << placer->RegroupWords( i ).ToStdString() << ")" )
            {
                double dist = 0.0;
                double s = base->ArclengthAt( drop, &dist );
                int    window = -1;

                for( const PNS::BRAID_BUNDLE::WINDOW& w : base->Windows() )
                {
                    if( s >= w.m_s0 && s <= w.m_s1 )
                        window = w.m_stage;
                }

                switch( o.m_regroup.m_kind )
                {
                case PNS::BRAID_PLAN::REGROUP_KIND::JOIN:
                case PNS::BRAID_PLAN::REGROUP_KIND::CURRENT:
                    BOOST_CHECK_LE( dist, reach );
                    BOOST_CHECK_EQUAL( window, o.m_stage );
                    break;

                case PNS::BRAID_PLAN::REGROUP_KIND::ALONE:
                    BOOST_CHECK_LE( dist, reach );
                    BOOST_CHECK_EQUAL( window, -1 );
                    break;

                case PNS::BRAID_PLAN::REGROUP_KIND::SURFACE:
                    BOOST_CHECK_GT( dist, reach );
                    break;
                }

                const int chosen = placer->DragRegroupTo( drop, reach );

                BOOST_CHECK_EQUAL( placer->RegroupHover(), i );
                BOOST_CHECK_EQUAL( chosen, o.m_available ? i : 0 );
                BOOST_CHECK_EQUAL( placer->Bundle()->ViaCount(), options[chosen].m_vias );

                if( o.m_available )
                {
                    BOOST_CHECK_EQUAL( o.m_vias, o.m_regroup.m_viaCount );
                    reached[o.m_regroup.m_kind]++;

                    if( i > 0 && !keepNet )
                    {
                        keepNet = handle.m_net;
                        keepOption = i;
                    }
                }

                // The status says what a drop here does, in words, with the via count
                bool said = false;

                for( const auto& [label, text] : placer->Status( false ) )
                {
                    if( !label.StartsWith( wxT( "Regroup" ) ) )
                        continue;

                    BOOST_TEST_MESSAGE( label << ": " << text );
                    said = text.StartsWith( placer->RegroupWords( chosen ) );

                    if( chosen > 0 )
                    {
                        said &= text.Contains( wxString::Format( wxT( "%d vias -> %d" ), before,
                                                                 options[chosen].m_vias ) );
                    }
                }

                BOOST_CHECK( said );
            }
        }

        // Let go: the plan as it was
        placer->EndRegroup( false );
        BOOST_CHECK_EQUAL( placer->Bundle()->ViaCount(), before );
    }

    for( const auto& [kind, count] : reached )
        BOOST_TEST_MESSAGE( PNS::BRAID_PLAN::RegroupName( kind ) << ": " << count << " reached" );

    BOOST_REQUIRE_MESSAGE( keepNet, "no open regrouping reached by its drop target" );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), 0 );

    // Dragged onto a target and Esc: nothing changes, no step
    BOOST_REQUIRE( placer->BeginEditStep() );
    BOOST_REQUIRE( placer->BeginRegroup( keepNet ) );

    VECTOR2I drop;
    BOOST_REQUIRE( placer->RegroupDropPoint( keepOption, regroupReach( placer ), drop ) );
    BOOST_REQUIRE_EQUAL( placer->DragRegroupTo( drop, regroupReach( placer ) ), keepOption );

    const int vias = placer->Bundle()->ViaCount();

    placer->CancelEditStep();
    BOOST_CHECK( !placer->IsRegrouping() );
    BOOST_CHECK_EQUAL( placer->Bundle()->ViaCount(), before );
    BOOST_CHECK( !placer->UsesHandMadeGroups() );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), 0 );

    // Dropped there: kept, one step; undo puts the plan back, redo brings it again
    BOOST_REQUIRE( placer->BeginEditStep() );
    BOOST_REQUIRE( placer->BeginRegroup( keepNet ) );
    BOOST_REQUIRE_EQUAL( placer->DragRegroupTo( drop, regroupReach( placer ) ), keepOption );
    placer->EndRegroup( true );
    BOOST_CHECK( placer->EndEditStep() );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), 1 );
    BOOST_CHECK( placer->UsesHandMadeGroups() );
    BOOST_CHECK_EQUAL( placer->Bundle()->ViaCount(), vias );

    BOOST_REQUIRE( placer->UndoEdit() );
    BOOST_CHECK( !placer->UsesHandMadeGroups() );
    BOOST_CHECK_EQUAL( placer->Bundle()->ViaCount(), before );

    BOOST_REQUIRE( placer->RedoEdit() );
    BOOST_CHECK( placer->UsesHandMadeGroups() );
    BOOST_CHECK_EQUAL( placer->Bundle()->ViaCount(), vias );

    // A regroup dropped on its own (no step open) is a step too
    BOOST_REQUIRE( placer->UndoEdit() );
    BOOST_REQUIRE( placer->BeginRegroup( keepNet ) );
    BOOST_REQUIRE_EQUAL( placer->DragRegroupTo( drop, regroupReach( placer ) ), keepOption );
    placer->EndRegroup( true );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), 1 );
    BOOST_CHECK_EQUAL( placer->RedoSteps(), 0 );

    m_router.AbortPlacement();
    m_router.StopRouting();
    BOOST_CHECK_EQUAL( m_iface.m_commits, 0 );
}


/// The fans of a bundle in a few numbers: pieces, their track length (IU), the vias among them.
static std::tuple<int, double, int> fanSignature( const PNS::BRAID_BUNDLE* aBundle )
{
    int    pieces = 0;
    double length = 0.0;
    int    vias = 0;

    for( const PNS::BRAID_BUNDLE::RUN& run : aBundle->Runs() )
    {
        for( const PNS::BRAID_BUNDLE::PIECE& piece : run.m_pieces )
        {
            if( !piece.m_fan )
                continue;

            pieces++;

            if( piece.m_kind == PNS::BRAID_BUNDLE::PIECE_KIND::VIA )
                vias++;
            else
                length += piece.m_line.Length();
        }
    }

    return { pieces, length, vias };
}


/// The stage windows' length along the spine, all together (IU).
static double windowsLength( const PNS::BRAID_BUNDLE* aBundle )
{
    double length = 0.0;

    for( const PNS::BRAID_BUNDLE::WINDOW& w : aBundle->Windows() )
        length += w.m_s1 - w.m_s0;

    return length;
}


/**
 * The least bend radius: the bundle's corners turn on it when it is larger than the bundle's
 * own, never on less; one edit step, undone and redone as one; the status says when it asked
 * for less than the bundle's own.
 */
BOOST_AUTO_TEST_CASE( BandBBendRadiusIsOneEditStep )
{
    setUp();

    PNS::BRAID_PLACER* placer = band( wxT( "J3" ), wxT( "J4" ) );

    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_REQUIRE( placer->IsEditing() );
    BOOST_REQUIRE( placer->Bundle() );

    const int    own = placer->OwnBendRadius();
    const int    steps = placer->UndoSteps();
    const int    larger = own + pcbIUScale.mmToIU( 2 );
    std::string  why;

    BOOST_REQUIRE_GT( own, 0 );
    BOOST_CHECK_EQUAL( placer->MinBendRadiusAsked(), 0 );
    BOOST_CHECK_CLOSE( placer->Bundle()->CornerRadius(), (double) own, 1e-3 );

    BOOST_REQUIRE( placer->SetMinBendRadius( larger ) );
    BOOST_CHECK( !placer->SetMinBendRadius( larger ) );
    BOOST_REQUIRE( placer->Bundle() );
    BOOST_CHECK_EQUAL( placer->Bundle()->CornerRadius(), (double) larger );
    BOOST_CHECK_EQUAL( placer->OwnBendRadius(), own );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), steps + 1 );
    BOOST_CHECK_MESSAGE( braidSpacingViolations( placer, why ) == 0, why );
    BOOST_CHECK( braidStatusSays( placer, wxT( "Spacing" ), wxT( "bends at least" ) ) );

    BOOST_REQUIRE( placer->UndoEdit() );
    BOOST_CHECK_EQUAL( placer->MinBendRadiusAsked(), 0 );
    BOOST_CHECK_CLOSE( placer->Bundle()->CornerRadius(), (double) own, 1e-3 );

    BOOST_REQUIRE( placer->RedoEdit() );
    BOOST_CHECK_EQUAL( placer->Bundle()->CornerRadius(), (double) larger );

    // Less than the bundle's own: its own, and the status says so
    BOOST_REQUIRE( placer->SetMinBendRadius( own / 2 ) );
    BOOST_CHECK_CLOSE( placer->Bundle()->CornerRadius(), (double) own, 1e-3 );
    BOOST_CHECK( braidStatusSays( placer, wxT( "Spacing" ), wxT( "the bundle's own is the "
                                                                 "least" ) ) );

    // Negative is none
    BOOST_REQUIRE( placer->SetMinBendRadius( -5 ) );
    BOOST_CHECK_EQUAL( placer->MinBendRadiusAsked(), 0 );

    m_router.StopRouting();
    BOOST_CHECK_EQUAL( m_iface.m_commits, 0 );
}


/**
 * The crossings: a gentler crossing slope and a lead at the vias each make the stage windows
 * longer; one edit step each; the slope is clamped to what the placer takes, the status saying
 * so.
 */
BOOST_AUTO_TEST_CASE( BandBCrossingLengthIsOneEditStep )
{
    setUp();

    PNS::BRAID_PLACER* placer = band( wxT( "J3" ), wxT( "J4" ) );

    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_REQUIRE( placer->IsEditing() );
    BOOST_REQUIRE( placer->Bundle() );
    BOOST_REQUIRE( !placer->Bundle()->Windows().empty() );

    const double windows = windowsLength( placer->Bundle() );
    const int    vias = placer->Bundle()->ViaCount();
    const int    steps = placer->UndoSteps();
    std::string  why;

    BOOST_CHECK_EQUAL( placer->CrossingSlope(), PNS::BRAID_PLACER::MAX_CROSSING_SLOPE );
    BOOST_CHECK_EQUAL( placer->CrossingLead(), 0 );

    BOOST_REQUIRE( placer->SetCrossingSlope( 0.45 ) );
    BOOST_CHECK( !placer->SetCrossingSlope( 0.45 ) );
    BOOST_REQUIRE( placer->Bundle() );
    BOOST_CHECK_GT( windowsLength( placer->Bundle() ), windows );
    BOOST_CHECK_EQUAL( placer->Bundle()->ViaCount(), vias );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), steps + 1 );
    BOOST_CHECK_MESSAGE( braidSpacingViolations( placer, why ) == 0, why );
    BOOST_CHECK( braidStatusSays( placer, wxT( "Spacing" ), wxT( "crossings 2.0 times the "
                                                                 "shortest" ) ) );

    BOOST_TEST_MESSAGE( "crossing slope 0.9 -> 0.45: windows " << windows / 1e6 << " -> "
                        << windowsLength( placer->Bundle() ) / 1e6 << " mm" );

    const double gentle = windowsLength( placer->Bundle() );

    // A lead at the vias: longer still, by twice the lead a window
    const int lead = pcbIUScale.mmToIU( 0.5 );

    BOOST_REQUIRE( placer->SetCrossingLead( lead ) );
    BOOST_CHECK_EQUAL( placer->CrossingLead(), lead );
    BOOST_CHECK_GT( windowsLength( placer->Bundle() ), gentle );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), steps + 2 );
    BOOST_CHECK_MESSAGE( braidSpacingViolations( placer, why ) == 0, why );
    BOOST_CHECK( braidStatusSays( placer, wxT( "Spacing" ), wxT( "0.500 mm lead" ) ) );

    BOOST_REQUIRE( placer->UndoEdit() );
    BOOST_CHECK_EQUAL( placer->CrossingLead(), 0 );
    BOOST_REQUIRE( placer->UndoEdit() );
    BOOST_CHECK_EQUAL( placer->CrossingSlope(), PNS::BRAID_PLACER::MAX_CROSSING_SLOPE );
    BOOST_CHECK_EQUAL( windowsLength( placer->Bundle() ), windows );

    // Gentler or steeper than the placer takes: clamped, and said
    BOOST_REQUIRE( placer->SetCrossingSlope( 0.01 ) );
    BOOST_CHECK_EQUAL( placer->CrossingSlope(), PNS::BRAID_PLACER::MIN_CROSSING_SLOPE );
    BOOST_CHECK( braidStatusSays( placer, wxT( "Spacing" ), wxT( "(clamped)" ) ) );

    BOOST_REQUIRE( placer->SetCrossingSlope( 3.0 ) );
    BOOST_CHECK_EQUAL( placer->CrossingSlope(), PNS::BRAID_PLACER::MAX_CROSSING_SLOPE );
    BOOST_CHECK( !placer->SetCrossingSlope( -1.0 ) );
    BOOST_CHECK( !placer->SetCrossingLead( -3 ) );

    m_router.StopRouting();
    BOOST_CHECK_EQUAL( m_iface.m_commits, 0 );
}


/**
 * The fan controls: the style and each number change the fans, one edit step each, undone as
 * one; out of range is clamped; the 45 degree style says so in the status.
 */
BOOST_AUTO_TEST_CASE( BandBFanControlsAreEditSteps )
{
    setUp();

    PNS::BRAID_PLACER* placer = band( wxT( "J3" ), wxT( "J4" ) );

    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_REQUIRE( placer->IsEditing() );
    BOOST_REQUIRE( placer->Bundle() );

    const PNS::BRAID_FAN_PARAMS defaults;
    const auto                  curved = fanSignature( placer->Bundle() );
    const int                   steps = placer->UndoSteps();

    BOOST_CHECK( placer->FanParams().m_style == PNS::BRAID_FAN_PARAMS::STYLE::CURVED );
    BOOST_CHECK_EQUAL( placer->FanMinRadius(), placer->TrackWidth() + placer->Clearance() );

    // The style: a different fan
    BOOST_REQUIRE( placer->SetFanStyle( PNS::BRAID_FAN_PARAMS::STYLE::STAIRCASE ) );
    BOOST_CHECK( !placer->SetFanStyle( PNS::BRAID_FAN_PARAMS::STYLE::STAIRCASE ) );
    BOOST_REQUIRE( placer->Bundle() );
    BOOST_CHECK( fanSignature( placer->Bundle() ) != curved );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), steps + 1 );
    BOOST_CHECK( braidStatusSays( placer, wxT( "Fanout" ), wxT( "45 degree fans" ) ) );

    BOOST_REQUIRE( placer->UndoEdit() );
    BOOST_CHECK( placer->FanParams().m_style == PNS::BRAID_FAN_PARAMS::STYLE::CURVED );
    BOOST_CHECK( fanSignature( placer->Bundle() ) == curved );
    BOOST_CHECK( !braidStatusSays( placer, wxT( "Fanout" ), wxT( "45 degree fans" ) ) );

    // A run out of the pads: the curves start further out
    BOOST_REQUIRE( placer->SetFanPadRun( pcbIUScale.mmToIU( 0.5 ) ) );
    BOOST_CHECK_EQUAL( placer->FanParams().m_padRun, pcbIUScale.mmToIU( 0.5 ) );
    BOOST_CHECK( fanSignature( placer->Bundle() ) != curved );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), steps + 1 );

    // The least radius, the stagger and the handle: each a step, each clamped
    BOOST_REQUIRE( placer->SetFanMinRadius( pcbIUScale.mmToIU( 0.8 ) ) );
    BOOST_CHECK_EQUAL( placer->FanMinRadius(), pcbIUScale.mmToIU( 0.8 ) );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), steps + 2 );

    BOOST_REQUIRE( placer->SetFanStagger( 5.0 ) );
    BOOST_CHECK_EQUAL( placer->FanParams().m_deltaStagger, PNS::BRAID_PLACER::MAX_FAN_STAGGER );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), steps + 3 );

    BOOST_REQUIRE( placer->SetFanHandle( 0.01 ) );
    BOOST_CHECK_EQUAL( placer->FanParams().m_handle, PNS::BRAID_PLACER::MIN_FAN_HANDLE );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), steps + 4 );
    BOOST_REQUIRE( placer->Bundle() );

    // Every fan control undone: the fans as they were
    for( int k = 0; k < 4; k++ )
        BOOST_REQUIRE( placer->UndoEdit() );

    BOOST_CHECK_EQUAL( placer->FanParams().m_padRun, defaults.m_padRun );
    BOOST_CHECK_EQUAL( placer->FanParams().m_handle, defaults.m_handle );
    BOOST_CHECK_EQUAL( placer->FanParams().m_deltaStagger, defaults.m_deltaStagger );
    BOOST_CHECK_EQUAL( placer->FanParams().m_minRadius, defaults.m_minRadius );
    BOOST_CHECK( fanSignature( placer->Bundle() ) == curved );

    // 0 is the body's own radius again
    BOOST_REQUIRE( placer->SetFanMinRadius( pcbIUScale.mmToIU( 0.8 ) ) );
    BOOST_REQUIRE( placer->SetFanMinRadius( 0 ) );
    BOOST_CHECK_EQUAL( placer->FanParams().m_minRadius, -1 );

    m_router.StopRouting();
    BOOST_CHECK_EQUAL( m_iface.m_commits, 0 );
}


/**
 * The new settings round-trip through the project file, and a new bundle starts from them: the
 * least bend radius, the crossings and the fans.
 */
BOOST_AUTO_TEST_CASE( BraidShapeSettingsRoundTripThroughProject )
{
    wxFileName dir( wxFileName::CreateTempFileName( wxT( "braid_shape_settings" ) ) );
    wxRemoveFile( dir.GetFullPath() );
    dir.AssignDir( dir.GetFullPath() );
    BOOST_REQUIRE( wxFileName::Mkdir( dir.GetPath(), wxS_DIR_DEFAULT, wxPATH_MKDIR_FULL ) );

    wxFileName pro( dir.GetPath(), wxT( "braid_shape.kicad_pro" ) );

    {
        wxFFile file( pro.GetFullPath(), wxT( "w" ) );
        BOOST_REQUIRE( file.IsOpened() );
        file.Write( wxT( "{ \"meta\": { \"filename\": \"braid_shape.kicad_pro\", "
                         "\"version\": 1 } }\n" ) );
    }

    {
        SETTINGS_MANAGER manager;
        BOOST_REQUIRE( manager.LoadProject( pro.GetFullPath() ) );

        BRAID_SETTINGS settings( &manager.Prj().GetProjectFile() );
        BOOST_CHECK_EQUAL( settings.m_minBendRadius, 0.0 );
        BOOST_CHECK_EQUAL( settings.m_crossingSlope, PNS::BRAID_PLACER::MAX_CROSSING_SLOPE );
        BOOST_CHECK_EQUAL( settings.m_fanStyle, 0 );
        BOOST_CHECK_CLOSE( settings.m_fanHandle, 1.0 / 3.0, 1e-9 );

        settings.m_minBendRadius = 4.0;
        settings.m_crossingSlope = 0.3;
        settings.m_crossingLead = 0.25;
        settings.m_fanStyle = 1;
        settings.m_fanMinRadius = 0.7;
        settings.m_fanStagger = 0.5;
        settings.m_fanHandle = 0.4;
        settings.m_fanPadRun = 0.2;

        BOOST_REQUIRE( manager.SaveProject() );
        BOOST_REQUIRE( manager.UnloadProject( &manager.Prj(), false ) );
    }

    {
        SETTINGS_MANAGER manager;
        BOOST_REQUIRE( manager.LoadProject( pro.GetFullPath() ) );

        BRAID_SETTINGS settings( &manager.Prj().GetProjectFile() );
        BOOST_CHECK_CLOSE( settings.m_minBendRadius, 4.0, 1e-9 );
        BOOST_CHECK_CLOSE( settings.m_crossingSlope, 0.3, 1e-9 );
        BOOST_CHECK_CLOSE( settings.m_crossingLead, 0.25, 1e-9 );
        BOOST_CHECK_EQUAL( settings.m_fanStyle, 1 );
        BOOST_CHECK_CLOSE( settings.m_fanMinRadius, 0.7, 1e-9 );
        BOOST_CHECK_CLOSE( settings.m_fanStagger, 0.5, 1e-9 );
        BOOST_CHECK_CLOSE( settings.m_fanHandle, 0.4, 1e-9 );
        BOOST_CHECK_CLOSE( settings.m_fanPadRun, 0.2, 1e-9 );

        BOOST_REQUIRE( manager.UnloadProject( &manager.Prj(), false ) );
    }

    wxFileName::Rmdir( dir.GetPath(), wxPATH_RMDIR_RECURSIVE );

    // A new bundle starts from them, and gives them back
    setUp();

    PNS::BRAID_PLACER* placer = band( wxT( "J3" ), wxT( "J4" ) );
    BRAID_SETTINGS     settings( nullptr );

    settings.m_minBendRadius = 4.0;
    settings.m_crossingSlope = 0.3;
    settings.m_crossingLead = 0.25;
    settings.m_fanStyle = 1;
    settings.m_fanMinRadius = 0.7;
    settings.m_fanStagger = 0.5;
    settings.m_fanHandle = 0.4;
    settings.m_fanPadRun = 0.2;
    settings.ApplyTo( *placer );

    BOOST_REQUIRE( placer->Bundle() );
    BOOST_CHECK_EQUAL( placer->Bundle()->CornerRadius(), (double) pcbIUScale.mmToIU( 4.0 ) );
    BOOST_CHECK_EQUAL( placer->CrossingSlope(), 0.3 );
    BOOST_CHECK_EQUAL( placer->CrossingLead(), pcbIUScale.mmToIU( 0.25 ) );
    BOOST_CHECK( placer->FanParams().m_style == PNS::BRAID_FAN_PARAMS::STYLE::STAIRCASE );
    BOOST_CHECK_EQUAL( placer->FanMinRadius(), pcbIUScale.mmToIU( 0.7 ) );
    BOOST_CHECK_EQUAL( placer->FanParams().m_deltaStagger, 0.5 );
    BOOST_CHECK_EQUAL( placer->FanParams().m_handle, 0.4 );
    BOOST_CHECK_EQUAL( placer->FanParams().m_padRun, pcbIUScale.mmToIU( 0.2 ) );

    BRAID_SETTINGS back( nullptr );
    BOOST_CHECK( back.TakeFrom( *placer ) );
    BOOST_CHECK( back == settings );
    BOOST_CHECK( !back.TakeFrom( *placer ) );

    m_router.StopRouting();
}


/**
 * Lengths in the frame's units: the words (Status()) and the panel's floors show a length in mm,
 * mils or inches with the unit; what they print parses back to the same length, as a typed
 * value with units does ("8mil", "0.2mm") whatever the units shown; the arrow keys step a
 * length in round steps of the units shown.  Millimetres by default, as before.
 */
BOOST_AUTO_TEST_CASE( LengthsInTheFramesUnits )
{
    using PLACER = PNS::BRAID_PLACER;

    const int eightMils = pcbIUScale.mmToIU( 8 * 0.0254 );

    BOOST_CHECK_EQUAL( PLACER::LengthIn( EDA_UNITS::MM, pcbIUScale.mmToIU( 0.2 ), 3 ),
                       wxT( "0.200 mm" ) );
    BOOST_CHECK_EQUAL( PLACER::LengthIn( EDA_UNITS::MILS, eightMils, 3 ), wxT( "8.0 mils" ) );
    BOOST_CHECK_EQUAL( PLACER::LengthIn( EDA_UNITS::MILS, pcbIUScale.mmToIU( 2.0 ), 1 ),
                       wxT( "79 mils" ) );
    BOOST_CHECK_EQUAL( PLACER::LengthIn( EDA_UNITS::INCH, eightMils, 3 ), wxT( "0.0080 in" ) );

    // Printed, then read back (as typed into the panel): the same length
    using EDA_UNIT_UTILS::UI::ValueFromString;

    for( EDA_UNITS units : { EDA_UNITS::MM, EDA_UNITS::MILS, EDA_UNITS::INCH } )
    {
        for( int iu : { eightMils, pcbIUScale.mmToIU( 0.2 ), pcbIUScale.mmToIU( 1.27 ) } )
        {
            const wxString text = PLACER::LengthIn( units, iu, 3 );
            const long long back = ValueFromString( pcbIUScale, units, text );

            // To the digits shown: a tenth of a mil, a micrometre, a tenth of a thousandth
            BOOST_CHECK_MESSAGE( std::abs( back - iu ) <= pcbIUScale.mmToIU( 0.0013 ),
                                 text << " reads back as " << back << ", not " << iu );
        }
    }

    // Typed with units: the units typed win over the units shown
    BOOST_CHECK_EQUAL( ValueFromString( pcbIUScale, EDA_UNITS::MM, wxT( "8mil" ) ), eightMils );
    BOOST_CHECK_EQUAL( ValueFromString( pcbIUScale, EDA_UNITS::MILS, wxT( "8" ) ), eightMils );
    BOOST_CHECK_EQUAL( ValueFromString( pcbIUScale, EDA_UNITS::MILS, wxT( "0.2mm" ) ),
                       pcbIUScale.mmToIU( 0.2 ) );

    // Steps: the parameter's in mm; whole or half mils; thousandths or half of one
    const int halfMil = pcbIUScale.mmToIU( 0.0127 );

    BOOST_CHECK_EQUAL( BraidLengthStep( EDA_UNITS::MM, 0.005 ), pcbIUScale.mmToIU( 0.005 ) );
    BOOST_CHECK_EQUAL( BraidLengthStep( EDA_UNITS::MILS, 0.005 ), halfMil );
    BOOST_CHECK_EQUAL( BraidLengthStep( EDA_UNITS::MILS, 0.05 ), 4 * halfMil );
    BOOST_CHECK_EQUAL( BraidLengthStep( EDA_UNITS::MILS, 0.5 ), 40 * halfMil );
    BOOST_CHECK_EQUAL( BraidLengthStep( EDA_UNITS::INCH, 0.005 ), halfMil );

    // The words in mils, when the tool says so; in mm by default
    setUp();

    PNS::BRAID_PLACER* placer = band( wxT( "J3" ), wxT( "J4" ) );
    BOOST_REQUIRE( placer->SetLaneGap( pcbIUScale.mmToIU( 20 * 0.0254 ) ) );
    BOOST_CHECK( braidStatusSays( placer, wxT( "Spacing" ), wxT( "lane gap 0.508 mm" ) ) );

    placer->SetLengthText(
            []( double aIU, int aMmDigits )
            {
                return PLACER::LengthIn( EDA_UNITS::MILS, aIU, aMmDigits );
            } );

    BOOST_CHECK( braidStatusSays( placer, wxT( "Spacing" ), wxT( "lane gap 20.0 mils" ) ) );
    BOOST_CHECK( braidStatusSays( placer, wxT( "Sizes" ), wxT( " mils" ) ) );
    BOOST_CHECK( !braidStatusSays( placer, wxT( "Sizes" ), wxT( " mm" ) ) );

    m_router.StopRouting();
}


/**
 * The braid panel's changes reach the bundle at once, through the path the panel uses
 * (BRAID_PANEL_LINK, BRAID_PANEL_APPLY): delivered while the routing loop waits, a change is run
 * straight away (not queued for the next canvas event), the bundle is rebuilt with it and the
 * canvas repaint is asked for, with no canvas event in between.  While drawing the spine and
 * while editing; a run of changes (a slider drag, typing) is one edit step, a check box one.
 * Sent while the tool is busy (not waiting), a change is queued instead.
 */
BOOST_AUTO_TEST_CASE( PanelChangesRebuildAtOnce )
{
    setUp();

    PNS::BRAID_PLACER* placer = band( wxT( "J3" ), wxT( "J4" ) );
    BOOST_REQUIRE( placer->Bundle() );
    BOOST_REQUIRE( !placer->IsEditing() );

    const std::vector<BRAID_PARAM>& params = BraidParams();

    auto indexOf =
            [&]( const std::string& aKey )
            {
                for( int i = 0; i < (int) params.size(); i++ )
                {
                    if( aKey == params[i].m_key )
                        return i;
                }

                return -1;
            };

    const int laneGap = indexOf( "lane_gap" );
    const int uniform = indexOf( "uniform_pitch" );
    BOOST_REQUIRE( laneGap >= 0 && uniform >= 0 );

    // The router tool's side, as ROUTER_TOOL::handleBraidPanel(): apply, then redraw
    BRAID_PANEL_APPLY apply;
    bool              waiting = true;
    int               ran = 0;
    int               posted = 0;
    int               refreshes = 0;
    int               redraws = 0;

    BRAID_PANEL_LINK link;
    link.m_toolWaiting = [&]() { return waiting; };
    link.m_runNow = [&]( const BRAID_PANEL_CHANGE& aChange )
                    {
                        ran++;

                        if( apply.Apply( *placer, aChange ).m_redraw )
                        {
                            redraws++;
                            BOOST_CHECK( m_router.Move( m_spineEnd, nullptr ) );
                        }
                    };
    link.m_post = [&]( const BRAID_PANEL_CHANGE& ) { posted++; };
    link.m_refresh = [&]() { refreshes++; };

    auto change =
            [&]( int aParam, BRAID_PANEL_CHANGE::PHASE aPhase, double aValue = 0.0 )
            {
                BRAID_PANEL_CHANGE c;
                c.m_param = aParam;
                c.m_phase = aPhase;
                c.m_value = aValue;
                link.Deliver( c );
            };

    using PHASE = BRAID_PANEL_CHANGE::PHASE;

    // Drawing the spine: the gap is the bundle's at once, the repaint asked for
    change( laneGap, PHASE::SET, 0.3 );
    BOOST_CHECK_EQUAL( ran, 1 );
    BOOST_CHECK_EQUAL( refreshes, 1 );
    BOOST_CHECK_EQUAL( redraws, 1 );
    BOOST_REQUIRE( placer->Bundle() );
    BOOST_CHECK_EQUAL( placer->Bundle()->LaneGap(), pcbIUScale.mmToIU( 0.3 ) );

    // Editing: a run of values (typing, a slider drag) is rebuilt at every value, one edit step
    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_REQUIRE( placer->IsEditing() );

    const int steps = placer->UndoSteps();

    change( laneGap, PHASE::BEGIN );

    for( double gap : { 0.35, 0.4, 0.45, 0.5 } )
    {
        change( laneGap, PHASE::SET, gap );
        BOOST_REQUIRE( placer->Bundle() );
        BOOST_CHECK_EQUAL( placer->Bundle()->LaneGap(), pcbIUScale.mmToIU( gap ) );
    }

    BOOST_CHECK( apply.StepOpen() );
    change( laneGap, PHASE::END );
    BOOST_CHECK( !apply.StepOpen() );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), steps + 1 );
    BOOST_CHECK_EQUAL( refreshes, 7 );

    // A check box: rebuilt at once, its own edit step
    const bool was = placer->Bundle()->UniformPitch();
    change( uniform, PHASE::SET, was ? 0.0 : 1.0 );
    BOOST_REQUIRE( placer->Bundle() );
    BOOST_CHECK_EQUAL( placer->Bundle()->UniformPitch(), !was );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), steps + 2 );

    // Undone as one: the gap before the run
    BOOST_REQUIRE( placer->UndoEdit() );
    BOOST_REQUIRE( placer->UndoEdit() );
    BOOST_CHECK_EQUAL( placer->Bundle()->LaneGap(), pcbIUScale.mmToIU( 0.3 ) );

    // The tool busy (the change sent from inside it): queued, not run
    waiting = false;
    const int ranBefore = ran;
    change( laneGap, PHASE::SET, 0.6 );
    BOOST_CHECK_EQUAL( ran, ranBefore );
    BOOST_CHECK_EQUAL( posted, 1 );
    BOOST_CHECK_EQUAL( placer->Bundle()->LaneGap(), pcbIUScale.mmToIU( 0.3 ) );

    m_router.StopRouting();
    BOOST_CHECK_EQUAL( m_iface.m_commits, 0 );
}


/**
 * The panel's pad entry, row alongside, reach, through-vias and layer change parameters, through
 * the very calls the panel makes (BraidParams()): each change is applied to the bundle in hand at
 * once and is one edit step, its value read back as the panel shows it, and Reset brings the
 * default back.  Every parameter key is unique.
 */
BOOST_AUTO_TEST_CASE( PanelPadEntryParams )
{
    setUp();

    PNS::BRAID_PLACER* placer = band( wxT( "J3" ), wxT( "J4" ) );

    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_REQUIRE( placer->IsEditing() );
    BOOST_REQUIRE( placer->Bundle() );

    const std::vector<BRAID_PARAM>& params = BraidParams();
    std::set<std::string>           keys;

    for( const BRAID_PARAM& param : params )
        BOOST_CHECK_MESSAGE( keys.insert( param.m_key ).second, "key twice: " << param.m_key );

    auto find =
            [&]( const std::string& aKey ) -> const BRAID_PARAM*
            {
                for( const BRAID_PARAM& param : params )
                {
                    if( aKey == param.m_key )
                        return &param;
                }

                return nullptr;
            };

    const std::vector<std::pair<std::string, double>> asks = {
        { "via_fan", 0.0 },           { "via_fan_rows", 1.0 },     { "via_fan_margin", 0.05 },
        { "via_fan_shifts", 4.0 },    { "via_fan_candidates", 3.0 }, { "escape_spots", 2.0 },
        { "via_in_pad", 1.0 },        { "facing_rows", 0.0 },      { "destination_reach", 6.0 },
        { "row_alongside", 0.0 },     { "row_pads", 5.0 },         { "row_angle", 45.0 },
        { "through_vias_only", 1.0 }, { "layer_change", 1.0 } };

    for( const auto& [key, value] : asks )
    {
        const BRAID_PARAM* param = find( key );
        BOOST_REQUIRE_MESSAGE( param, "no panel parameter " << key );
        BOOST_REQUIRE( param->m_get && param->m_set );

        const int    steps = placer->UndoSteps();
        const double before = param->m_get( *placer );

        BOOST_CHECK_MESSAGE( before != value, key << " asks for what it has" );
        BOOST_CHECK_MESSAGE( param->m_set( *placer, value ), key << " changed nothing" );
        BOOST_CHECK_CLOSE( param->m_get( *placer ), value, 1e-6 );
        BOOST_CHECK_EQUAL( placer->UndoSteps(), steps + 1 );
        BOOST_REQUIRE( placer->Bundle() );

        // Reset: the default again (through vias only: as the board, which has no blind vias)
        BOOST_CHECK( param->m_set( *placer, param->m_default ) );

        if( key == "through_vias_only" )
            BOOST_CHECK_EQUAL( param->m_get( *placer ), 1.0 );
        else
            BOOST_CHECK_CLOSE( param->m_get( *placer ), param->m_default, 1e-6 );

        BOOST_TEST_MESSAGE( key << ": " << before << " -> " << value << " -> "
                            << param->m_get( *placer ) );
    }

    // The layer change the panel adds sits half way along the body
    const BRAID_PARAM* change = find( "layer_change" );
    BOOST_REQUIRE( change->m_set( *placer, 1.0 ) );
    BOOST_REQUIRE( placer->LayerChangeAsked() );
    BOOST_CHECK_CLOSE( *placer->LayerChangeAsked(), placer->Bundle()->Length() / 2.0, 5.0 );
    BOOST_CHECK( !change->m_set( *placer, 1.0 ) );

    m_router.AbortPlacement();
    m_router.StopRouting();
}


/**
 * The pad entry, row alongside, destination reach and through-vias settings round-trip through
 * the project file (through vias only as asked, not as the board), a new bundle starts from them,
 * and gives them back.
 */
BOOST_AUTO_TEST_CASE( BraidPadEntrySettingsRoundTripThroughProject )
{
    wxFileName dir( wxFileName::CreateTempFileName( wxT( "braid_pad_entry_settings" ) ) );
    wxRemoveFile( dir.GetFullPath() );
    dir.AssignDir( dir.GetFullPath() );
    BOOST_REQUIRE( wxFileName::Mkdir( dir.GetPath(), wxS_DIR_DEFAULT, wxPATH_MKDIR_FULL ) );

    wxFileName pro( dir.GetPath(), wxT( "braid_pad_entry.kicad_pro" ) );

    {
        wxFFile file( pro.GetFullPath(), wxT( "w" ) );
        BOOST_REQUIRE( file.IsOpened() );
        file.Write( wxT( "{ \"meta\": { \"filename\": \"braid_pad_entry.kicad_pro\", "
                         "\"version\": 1 } }\n" ) );
    }

    auto ask =
            []( BRAID_SETTINGS& aSettings )
            {
                aSettings.m_throughViasOnly = 0;
                aSettings.m_destinationReach = 7.5;
                aSettings.m_viaFan = false;
                aSettings.m_viaFanRows = 3;
                aSettings.m_viaFanMargin = 0.05;
                aSettings.m_viaFanShifts = 5;
                aSettings.m_viaFanCandidates = 9;
                aSettings.m_escapeSpots = 4;
                aSettings.m_viaInPad = true;
                aSettings.m_facingRows = false;
                aSettings.m_rowAlongside = false;
                aSettings.m_rowPads = 6;
                aSettings.m_rowAngle = 20.0;
            };

    {
        SETTINGS_MANAGER manager;
        BOOST_REQUIRE( manager.LoadProject( pro.GetFullPath() ) );

        BRAID_SETTINGS              settings( &manager.Prj().GetProjectFile() );
        const PNS::BRAID_FAN_PARAMS fan;

        // A project that never touched them: the defaults, through vias as the board
        BOOST_CHECK_EQUAL( settings.m_throughViasOnly, -1 );
        BOOST_CHECK_CLOSE( settings.m_destinationReach, 12.0, 1e-9 );
        BOOST_CHECK_EQUAL( settings.m_viaFan, fan.m_viaFan );
        BOOST_CHECK_EQUAL( settings.m_viaFanRows, fan.m_viaFanRows );
        BOOST_CHECK_EQUAL( settings.m_escapeSpots, fan.m_escapeSpots );
        BOOST_CHECK( settings.m_rowAlongside );
        BOOST_CHECK_EQUAL( settings.m_rowPads, 3 );

        ask( settings );

        BOOST_REQUIRE( manager.SaveProject() );
        BOOST_REQUIRE( manager.UnloadProject( &manager.Prj(), false ) );
    }

    {
        SETTINGS_MANAGER manager;
        BOOST_REQUIRE( manager.LoadProject( pro.GetFullPath() ) );

        BRAID_SETTINGS settings( &manager.Prj().GetProjectFile() );
        BRAID_SETTINGS asked( nullptr );

        ask( asked );
        BOOST_CHECK( settings == asked );
        BOOST_CHECK_EQUAL( settings.m_throughViasOnly, 0 );
        BOOST_CHECK_CLOSE( settings.m_viaFanMargin, 0.05, 1e-9 );
        BOOST_CHECK_CLOSE( settings.m_rowAngle, 20.0, 1e-9 );

        BOOST_REQUIRE( manager.UnloadProject( &manager.Prj(), false ) );
    }

    wxFileName::Rmdir( dir.GetPath(), wxPATH_RMDIR_RECURSIVE );

    // A new bundle starts from them, and gives them back
    setUp();

    PNS::BRAID_PLACER* placer = band( wxT( "J3" ), wxT( "J4" ) );
    BRAID_SETTINGS     settings( nullptr );

    ask( settings );
    settings.ApplyTo( *placer );

    BOOST_REQUIRE( placer->Bundle() );
    BOOST_REQUIRE( placer->ThroughViasOnlyAsked() );
    BOOST_CHECK( !*placer->ThroughViasOnlyAsked() );
    BOOST_CHECK_EQUAL( placer->DestinationReach(), pcbIUScale.mmToIU( 7.5 ) );
    BOOST_CHECK( !placer->FanParams().m_viaFan );
    BOOST_CHECK_EQUAL( placer->FanParams().m_viaFanRows, 3 );
    BOOST_CHECK_EQUAL( placer->FanParams().m_viaFanMargin, pcbIUScale.mmToIU( 0.05 ) );
    BOOST_CHECK_EQUAL( placer->FanParams().m_viaFanShifts, 5 );
    BOOST_CHECK_EQUAL( placer->FanParams().m_viaFanCandidates, 9 );
    BOOST_CHECK_EQUAL( placer->FanParams().m_escapeSpots, 4 );
    BOOST_CHECK( placer->FanParams().m_viaInPad );
    BOOST_CHECK( !placer->FanParams().m_facingRows );
    BOOST_CHECK( !placer->RowAlongside() );
    BOOST_CHECK_EQUAL( placer->RowPads(), 6 );
    BOOST_CHECK_EQUAL( placer->RowAngle(), 20.0 );

    BRAID_SETTINGS back( nullptr );
    BOOST_CHECK( back.TakeFrom( *placer ) );
    BOOST_CHECK( back == settings );
    BOOST_CHECK( !back.TakeFrom( *placer ) );

    m_router.StopRouting();
}


/**
 * The arrival hint: band B reverses its six nets onto J4.  Met from its other side, J4's row
 * gives its lanes in the reverse order, so the plan needs no stage at all; the hint says how many
 * vias that saves, as BRAID_PLAN gives them.
 */
BOOST_AUTO_TEST_CASE( BandBArrivalHint )
{
    setUp();

    PNS::BRAID_PLACER*       placer = band( wxT( "J3" ), wxT( "J4" ) );
    const PNS::BRAID_BUNDLE* bundle = placer->Bundle();

    BOOST_REQUIRE( bundle && bundle->Plan() );

    const std::vector<int>& start = bundle->Plan()->StartOrder();
    std::vector<int>        mirrored = bundle->Plan()->TargetOrder();

    std::reverse( mirrored.begin(), mirrored.end() );

    const int now = PNS::BRAID_PLAN( start, bundle->Plan()->TargetOrder(), {} ).ViaCount();
    const int then = PNS::BRAID_PLAN( start, mirrored, {} ).ViaCount();

    BOOST_TEST_MESSAGE( "band B: " << now << " stage vias as it arrives, " << then
                        << " from the other side" );

    const std::vector<PNS::BRAID_PLACER::ARRIVAL_HINT> hints = placer->ArrivalHints();
    const PNS::BRAID_PLACER::ARRIVAL_HINT*              atEnd = nullptr;

    for( const PNS::BRAID_PLACER::ARRIVAL_HINT& hint : hints )
    {
        if( hint.m_atEnd )
            atEnd = &hint;
    }

    BOOST_REQUIRE( atEnd );
    BOOST_CHECK_EQUAL( atEnd->m_vias, now );
    BOOST_CHECK_EQUAL( atEnd->m_mirroredVias, then );
    BOOST_CHECK_LT( then, now );

    // A full reversal: from the other side, no crossing at all
    BOOST_CHECK_EQUAL( then, 0 );

    BOOST_CHECK( braidStatusSays( placer, wxT( "Approach" ),
                                  wxString::Format( wxT( "arriving at the end pads from the other "
                                                         "side would need %d fewer vias" ),
                                                    now - then ) ) );

    m_router.StopRouting();
}


/**
 * No hint where it would not help: band C keeps its order (no stage, so nothing to save by
 * arriving from the other side), and its underpass's track runs on far past the bundle both ways.
 */
BOOST_AUTO_TEST_CASE( BandCNoHint )
{
    setUp();

    PNS::BRAID_PLACER* placer = band( wxT( "J5" ), wxT( "J6" ) );

    BOOST_REQUIRE( placer->Bundle() );
    BOOST_REQUIRE_GE( placer->Bundle()->Underpasses().size(), 1 );

    BOOST_CHECK( placer->ArrivalHints().empty() );
    BOOST_CHECK( placer->UnderpassHints().empty() );
    BOOST_CHECK( placer->HintText().empty() );
    BOOST_CHECK( !braidStatusSays( placer, wxT( "Approach" ), wxEmptyString ) );
    BOOST_CHECK( !braidStatusSays( placer, wxT( "Underpass" ), wxEmptyString ) );

    m_router.StopRouting();
}


/**
 * The underpass hint: band C's F.Cu track across, cut short so it ends a little north of the
 * bundle.  Going round that end saves the underpass's vias, two a net; the hint says where and
 * which way.
 */
BOOST_AUTO_TEST_CASE( BandCUnderpassHint )
{
    setUp();

    // The F.Cu track across band C, x 82 mm, from y 108 to 132 mm: now from 3 mm north of the
    // band's middle
    FOOTPRINT* j5 = m_board->FindFootprintByReference( wxT( "J5" ) );
    BOOST_REQUIRE( j5 );

    BOX2I column( j5->Pads().front()->GetPosition() );

    for( PAD* pad : j5->Pads() )
        column.Merge( pad->GetPosition() );

    PCB_TRACK* across = nullptr;

    for( PCB_TRACK* track : m_board->Tracks() )
    {
        if( track->Type() == PCB_TRACE_T && track->GetLayer() == F_Cu
            && track->GetStart().x == pcbIUScale.mmToIU( 82 ) )
        {
            across = track;
        }
    }

    BOOST_REQUIRE( across );

    const int top = column.Centre().y - pcbIUScale.mmToIU( 3 );

    across->SetStart( VECTOR2I( across->GetStart().x, top ) );
    m_router.ClearWorld();
    m_router.SyncWorld();

    PNS::BRAID_PLACER* placer = band( wxT( "J5" ), wxT( "J6" ) );

    BOOST_REQUIRE( placer->Bundle() );
    BOOST_REQUIRE_GE( placer->Bundle()->Underpasses().size(), 1 );

    const std::vector<PNS::BRAID_PLACER::UNDERPASS_HINT> hints = placer->UnderpassHints();

    BOOST_REQUIRE_EQUAL( hints.size(), 1 );

    const PNS::BRAID_PLACER::UNDERPASS_HINT& hint = hints.front();

    BOOST_TEST_MESSAGE( "underpass hint: at " << hint.m_at << ", track end " << hint.m_trackEnd
                        << " " << hint.m_endDistance / 1e6 << " mm from the bundle's edge; "
                        << hint.m_vias << " vias" );

    BOOST_CHECK_EQUAL( hint.m_vias, 2 * (int) placer->Bundle()->Runs().size() );
    BOOST_CHECK_EQUAL( hint.m_tracks, 1 );
    BOOST_CHECK_EQUAL( hint.m_trackEnd, VECTOR2I( pcbIUScale.mmToIU( 82 ), top ) );
    BOOST_CHECK_LE( hint.m_endDistance,
                    PNS::BRAID_PLACER::UNDERPASS_HINT_WIDTHS * placer->Bundle()->Width() );
    BOOST_CHECK_LT( std::abs( hint.m_at.x - pcbIUScale.mmToIU( 82 ) ), pcbIUScale.mmToIU( 1 ) );

    BOOST_CHECK( braidStatusSays( placer, wxT( "Underpass" ),
                                  wxString::Format( wxT( "costs %d vias: going round the end of "
                                                         "that track" ),
                                                    hint.m_vias ) ) );
    BOOST_CHECK( braidStatusSays( placer, wxT( "Underpass" ), wxT( "to the north" ) ) );

    m_router.StopRouting();
}


/**
 * Natural spines (the owner's report: "the middle example fails under most circumstances", and
 * "a pretty severe regression in how much of a straight run we force"): what a person draws
 * between a band's two connectors.  Straight between the rows, a millimetre or three off their
 * middle, shorter at either end, one bend around what is in the way, wiggles of 20 to 60
 * degrees a few millimetres apart, a bend right by the pads at each end, an S right after the
 * start.  At the panel's defaults and at the owner's playground project's values (lane gap
 * 1 mm, crossings 4.5 times the shortest, ramps at 12 degrees: gentle crossings and ramps that
 * once needed straights the wiggles do not have), each must give a bundle that is accepted,
 * every net connected, no collision, no stage run past the spine's end or squeezed, and its own
 * lanes at their spacing.  Lanes open, close and cross on curves as on straights; crossings
 * steepen only when the spine has no room for them as gentle as asked.
 */
struct NATURAL_SPINE
{
    const char*           m_name;
    std::vector<VECTOR2D> m_pts;     ///< Board mm.
};


/// The natural spines between columns at x = 52 and 148 whose pads' middle is aY.
static std::vector<NATURAL_SPINE> naturalSpines( double aY, bool aAroundHole )
{
    const double y = aY;

    std::vector<NATURAL_SPINE> spines = {
        { "straight",        { { 55, y }, { 145, y } } },
        { "row to row",      { { 52, y }, { 148, y } } },
        { "up 1",            { { 55, y - 1 }, { 145, y - 1 } } },
        { "down 1",          { { 55, y + 1 }, { 145, y + 1 } } },
        { "up 3",            { { 55, y - 3 }, { 145, y - 3 } } },
        { "down 3",          { { 55, y + 3 }, { 145, y + 3 } } },
        { "short 5",         { { 57, y }, { 143, y } } },
        { "short 10",        { { 62, y }, { 138, y } } },
        { "bump",            { { 55, y }, { 70, y }, { 78, y + 3 }, { 86, y }, { 145, y } } },
        { "hat",             { { 55, y }, { 65, y }, { 72, y - 4 }, { 80, y - 4 }, { 88, y },
                               { 145, y } } },
        { "wiggle",          { { 55, y }, { 110, y }, { 117, y + 4 }, { 124, y },
                               { 131, y - 4 }, { 145, y } } },
        { "zigzag",          { { 55, y }, { 63, y + 3 }, { 71, y }, { 79, y + 3 }, { 87, y },
                               { 145, y } } },
        { "bent at the ends", { { 55, y - 3 }, { 58, y }, { 142, y }, { 145, y + 3 } } },
        { "S at the start",  { { 55, y }, { 59, y }, { 65, y + 2 }, { 145, y + 2 } } },
    };

    if( aAroundHole )
    {
        spines.push_back( { "bend above the hole", { { 55, y }, { 100, 85 }, { 145, y } } } );
        spines.push_back( { "bend below the hole", { { 55, y }, { 100, 95.5 }, { 145, y } } } );
    }

    return spines;
}


/**
 * Draw every natural spine for the band aFrom -> aTo (pads' middle aY), at the defaults and at
 * the owner's values, and check each.
 */
static void checkNaturalSpines( BRAID_TEST_BOARD_FIXTURE& aF, const wxString& aFrom,
                                const wxString& aTo, double aY, bool aAroundHole )
{
    FOOTPRINT* from = aF.m_board->FindFootprintByReference( aFrom );
    BOOST_REQUIRE( from && aF.m_board->FindFootprintByReference( aTo ) );

    auto mm =
            []( const VECTOR2D& aP )
            {
                return VECTOR2I( pcbIUScale.mmToIU( aP.x ), pcbIUScale.mmToIU( aP.y ) );
            };

    for( bool owners : { false, true } )
    {
        for( const NATURAL_SPINE& spine : naturalSpines( aY, aAroundHole ) )
        {
            BOOST_TEST_CONTEXT( aFrom << " -> " << aTo << ", " << spine.m_name << ", "
                                      << ( owners ? "the owner's values" : "defaults" ) )
            {
                std::vector<PNS::ITEM*> items;

                for( PAD* pad : from->Pads() )
                {
                    PNS::ITEM* item = aF.m_router.GetWorld()->FindItemByParent( pad );
                    BOOST_REQUIRE( item );
                    items.push_back( item );
                }

                PNS::SIZES_SETTINGS sizes( aF.m_router.Sizes() );
                BOOST_REQUIRE( aF.m_iface.ImportSizes( sizes, items[0], nullptr,
                                                       from->GetPosition() ) );
                aF.m_router.UpdateSizes( sizes );

                const VECTOR2I start = mm( spine.m_pts.front() );
                const VECTOR2I end = mm( spine.m_pts.back() );

                BOOST_REQUIRE( aF.m_router.StartRouting( start, nullptr, aF.m_front ) );

                PNS::BRAID_PLACER* placer = dynamic_cast<PNS::BRAID_PLACER*>( aF.m_router.Placer() );
                BOOST_REQUIRE( placer );
                placer->SetThroughViasOnly( aF.m_throughOnly );
                placer->SetBundlePads( items );

                for( size_t k = 1; k < spine.m_pts.size(); k++ )
                {
                    const VECTOR2I p = mm( spine.m_pts[k] );
                    BOOST_REQUIRE( aF.m_router.Move( p, nullptr ) );
                    BOOST_CHECK( !aF.m_router.FixRoute( p, nullptr, false, false ) );
                }

                // Drawing finished: editing, where the panel's values apply
                BOOST_CHECK( !aF.m_router.FixRoute( end, nullptr, true, false ) );
                BOOST_REQUIRE( placer->IsEditing() );

                if( owners )
                {
                    placer->SetLaneGap( pcbIUScale.mmToIU( 1.0 ) );
                    placer->SetCrossingSlope( 0.20089285714285715 );
                    placer->SetRampSlope( 0.2125565616700221 );
                }

                const PNS::BRAID_BUNDLE* bundle = placer->Bundle();
                BOOST_REQUIRE( bundle );

                std::string problems;

                for( const PNS::BRAID_BUNDLE::PROBLEM& problem : bundle->Problems() )
                    problems += std::string( " " ) + PNS::BRAID_BUNDLE::ProblemName( problem.m_kind );

                BOOST_CHECK_MESSAGE( placer->CommitRefusal().IsEmpty(),
                                     placer->CommitRefusal().ToStdString() );
                BOOST_CHECK_EQUAL( placer->ConnectedNets(), (int) items.size() );
                BOOST_CHECK_EQUAL( placer->Collisions(), 0 );
                BOOST_CHECK_MESSAGE( problems.empty(), "problems:" << problems );

                // Crossings made steeper than asked, for want of spine, are said
                if( bundle->CrossingSteepened() )
                    BOOST_CHECK( braidStatusSays( placer, wxT( "Spacing" ), wxT( "steepened" ) ) );

                std::string why;

                if( owners )
                    BOOST_CHECK_MESSAGE( braidSpacingViolations( placer, why ) == 0, why );

                BOOST_TEST_MESSAGE( aFrom << " " << spine.m_name << ( owners ? " (owner's)" : "" )
                                    << ": " << bundle->Windows().size() << " stages, "
                                    << bundle->ViaCount() << " vias, crossing slope "
                                    << bundle->CrossingSlopeUsed() << ", connected "
                                    << placer->ConnectedNets() << "/" << items.size() );

                aF.m_router.StopRouting();
            }
        }
    }
}


/// Band B, J3 -> J4, six nets fully reversed, a hole in the way: the natural spines.
BOOST_AUTO_TEST_CASE( BandBNaturalSpines )
{
    setUp();
    checkNaturalSpines( *this, wxT( "J3" ), wxT( "J4" ), 84 + 2.5 * 2.54, true );
}


/// The same for bands A (eight nets shuffled, two holes) and C (four nets, copper across).
BOOST_AUTO_TEST_CASE( BandsACNaturalSpines )
{
    setUp();
    checkNaturalSpines( *this, wxT( "J1" ), wxT( "J2" ), 52 + 3.5 * 2.54, false );
    checkNaturalSpines( *this, wxT( "J5" ), wxT( "J6" ), 116 + 1.5 * 2.54, false );
}


BOOST_AUTO_TEST_SUITE_END()


/**
 * Layers: braid-router's 4-layer test board (qa/data/pcbnew/braid_test4, testboard/make_board.py
 * --layers 4).  braid_test4 lets blind and buried vias be (no rule forbids them);
 * braid_test4_through is the same board with a .kicad_dru that forbids them.  A bundle still
 * runs on two layers: its front layer and the other one, from the routing layer pair or chosen.
 */
namespace
{

/// The board track of net aNet (by name), the first; null for none.
PCB_TRACK* boardTrack( BOARD* aBoard, const wxString& aNet )
{
    for( PCB_TRACK* track : aBoard->Tracks() )
    {
        if( track->Type() == PCB_TRACE_T && track->GetNetname() == aNet )
            return track;
    }

    return nullptr;
}


/// Every via of a bundle, and every track piece's PNS layer.
std::vector<VECTOR2I> bundleVias( const PNS::BRAID_BUNDLE& aBundle )
{
    std::vector<VECTOR2I> vias;

    for( const PNS::BRAID_BUNDLE::RUN& run : aBundle.Runs() )
    {
        for( const PNS::BRAID_BUNDLE::PIECE& piece : run.m_pieces )
        {
            if( piece.m_kind == PNS::BRAID_BUNDLE::PIECE_KIND::VIA )
                vias.push_back( piece.m_pos );
        }
    }

    return vias;
}


std::set<int> bundleTrackLayers( const PNS::BRAID_BUNDLE& aBundle )
{
    std::set<int> layers;

    for( const PNS::BRAID_BUNDLE::RUN& run : aBundle.Runs() )
    {
        for( const PNS::BRAID_BUNDLE::PIECE& piece : run.m_pieces )
        {
            if( piece.m_kind == PNS::BRAID_BUNDLE::PIECE_KIND::TRACK )
                layers.insert( piece.m_layer );
        }
    }

    return layers;
}


/// Distance from aP to a board track's centre line, less its half width: <= 0 on its copper.
int fromCopper( const PCB_TRACK* aTrack, const VECTOR2I& aP )
{
    return SEG( aTrack->GetStart(), aTrack->GetEnd() ).Distance( aP ) - aTrack->GetWidth() / 2;
}

} // namespace


BOOST_FIXTURE_TEST_SUITE( PnsBraidFourLayers, BRAID_TEST_BOARD_FIXTURE )


/**
 * Band B with the layer pair F.Cu + In2.Cu, blind vias allowed: the vias are blind and span
 * exactly F.Cu..In2.Cu.  The wide B.Cu track under the band's left part is no obstacle to them
 * (vias stand over it); the wide In1.Cu track under its right part is (no via on it).  The
 * probe says so directly too.  Committed: tracks on F.Cu and In2.Cu, blind vias F.Cu-In2.Cu.
 */
BOOST_AUTO_TEST_CASE( BlindViasFrontIn2 )
{
    setUp( wxT( "braid_test4/braid_test4" ) );
    m_pair = std::make_pair( F_Cu, In2_Cu );

    const int in2 = m_iface.GetPNSLayerFromBoardLayer( In2_Cu );

    BOOST_REQUIRE_EQUAL( m_board->GetCopperLayerCount(), 4 );

    PNS::BRAID_PLACER*               placer = band( wxT( "J3" ), wxT( "J4" ) );
    const PNS::BRAID_BUNDLE*         bundle = placer->Bundle();
    const PNS::BRAID_PLACER::LAYERS& layers = placer->BundleLayers();

    picture( placer );

    BOOST_CHECK_EQUAL( layers.m_front, m_front );
    BOOST_CHECK_EQUAL( layers.m_other, in2 );
    BOOST_CHECK( layers.m_otherFrom == PNS::BRAID_PLACER::OTHER_FROM::PAIR );
    BOOST_CHECK( layers.m_viaType == VIATYPE::BLIND );
    BOOST_CHECK_EQUAL( layers.m_viaLayers.Start(), m_front );
    BOOST_CHECK_EQUAL( layers.m_viaLayers.End(), in2 );
    BOOST_CHECK( layers.m_problems.empty() );
    BOOST_CHECK( placer->LayerPairText() == wxT( "F.Cu + In2.Cu, blind vias F.Cu-In2.Cu" ) );

    BOOST_CHECK( bundleTrackLayers( *bundle ) == std::set<int>( { m_front, in2 } ) );
    BOOST_CHECK_GT( bundle->ViaCount(), 0 );
    BOOST_CHECK( bundle->Fits() );
    BOOST_CHECK_EQUAL( placer->BodyCollisions(), 0 );

    // Where the vias stand: over the B.Cu track, never on the In1.Cu one
    const PCB_TRACK* underB = boardTrack( m_board.get(), wxT( "OBS_BB" ) );
    const PCB_TRACK* underIn1 = boardTrack( m_board.get(), wxT( "OBS_IN1B" ) );
    BOOST_REQUIRE( underB && underIn1 );

    const int viaR = m_router.Sizes().ViaDiameter() / 2;
    int       overB = 0;

    for( const VECTOR2I& via : bundleVias( *bundle ) )
    {
        if( fromCopper( underB, via ) < 0 )
            overB++;

        BOOST_CHECK_MESSAGE( fromCopper( underIn1, via ) > viaR,
                             "a blind via at " << via << " stands on the In1.Cu track" );
    }

    BOOST_TEST_MESSAGE( overB << " of " << bundle->ViaCount() << " blind vias over the B.Cu track" );
    BOOST_CHECK_GT( overB, 0 );

    // The probe itself: a blind F.Cu-In2.Cu via on the B.Cu track is clear, on the In1.Cu
    // track it is not
    PNS::COLLISION_SEARCH_OPTIONS opts;
    opts.m_limitCount = 1;

    auto blocked =
            [&]( const PCB_TRACK* aTrack )
            {
                PNS::VIA probe( ( aTrack->GetStart() + aTrack->GetEnd() ) / 2, layers.m_viaLayers,
                                m_router.Sizes().ViaDiameter(), m_router.Sizes().ViaDrill(),
                                nullptr, VIATYPE::BLIND );
                return m_router.GetWorld()->CheckColliding( &probe, opts ).has_value();
            };

    BOOST_CHECK( !blocked( underB ) );
    BOOST_CHECK( blocked( underIn1 ) );

    // The status names the pair
    bool named = false;

    for( const auto& [label, text] : placer->Status() )
        named |= label == wxT( "Layers" ) && text.Contains( wxT( "F.Cu + In2.Cu" ) );

    BOOST_CHECK( named );

    // Commit: the board gets F.Cu and In2.Cu tracks and blind vias F.Cu-In2.Cu
    const int vias = bundle->ViaCount();

    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_REQUIRE( placer->IsEditing() );
    BOOST_CHECK( m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    m_router.StopRouting();

    BOOST_CHECK_EQUAL( m_iface.m_commits, 1 );
    BOOST_REQUIRE_EQUAL( (int) m_iface.m_boardVias.size(), vias );

    for( const RECORDING_IFACE::BOARD_VIA& via : m_iface.m_boardVias )
    {
        BOOST_CHECK( via.m_type == VIATYPE::BLIND );
        BOOST_CHECK( via.m_blind );
        BOOST_CHECK_EQUAL( via.m_top, F_Cu );
        BOOST_CHECK_EQUAL( via.m_bottom, In2_Cu );
    }

    for( PCB_LAYER_ID layer : m_iface.m_segmentLayers )
        BOOST_CHECK( layer == F_Cu || layer == In2_Cu );
}


/**
 * Band A with the layer pair F.Cu + B.Cu: through vias, which keep off the wide In1.Cu track
 * across the band, while the bundle's F.Cu tracks run straight over it.  Committed: through
 * vias.
 */
BOOST_AUTO_TEST_CASE( ThroughViasAvoidIn1Track )
{
    setUp( wxT( "braid_test4/braid_test4" ) );
    m_pair = std::make_pair( F_Cu, B_Cu );

    PNS::BRAID_PLACER*               placer = band( wxT( "J1" ), wxT( "J2" ) );
    const PNS::BRAID_BUNDLE*         bundle = placer->Bundle();
    const PNS::BRAID_PLACER::LAYERS& layers = placer->BundleLayers();

    picture( placer );

    BOOST_CHECK_EQUAL( layers.m_other, m_back );
    BOOST_CHECK( layers.m_viaType == VIATYPE::THROUGH );
    BOOST_CHECK_EQUAL( layers.m_viaLayers.Start(), m_front );
    BOOST_CHECK_EQUAL( layers.m_viaLayers.End(), m_back );
    BOOST_CHECK( placer->LayerPairText() == wxT( "F.Cu + B.Cu, through vias" ) );
    BOOST_CHECK_GT( bundle->ViaCount(), 0 );
    BOOST_CHECK( bundle->Fits() );
    BOOST_CHECK_EQUAL( placer->BodyCollisions(), 0 );

    const PCB_TRACK* across = boardTrack( m_board.get(), wxT( "OBS_IN1A" ) );
    BOOST_REQUIRE( across );

    const int viaR = m_router.Sizes().ViaDiameter() / 2;

    for( const VECTOR2I& via : bundleVias( *bundle ) )
    {
        BOOST_CHECK_MESSAGE( fromCopper( across, via ) > viaR,
                             "a through via at " << via << " stands on the In1.Cu track" );
    }

    // F.Cu tracks of the bundle cross the In1.Cu track's line
    const SEG line( across->GetStart(), across->GetEnd() );
    int       over = 0;

    for( const PNS::BRAID_BUNDLE::RUN& run : bundle->Runs() )
    {
        for( const PNS::BRAID_BUNDLE::PIECE& piece : run.m_pieces )
        {
            if( piece.m_kind != PNS::BRAID_BUNDLE::PIECE_KIND::TRACK || piece.m_layer != m_front )
                continue;

            for( const BRAID_QA::STROKE& stroke : BRAID_QA::Strokes( piece.m_line ) )
                over += stroke.m_seg.Intersects( line ) ? 1 : 0;
        }
    }

    BOOST_TEST_MESSAGE( over << " F.Cu track segments cross the In1.Cu track" );
    BOOST_CHECK_GT( over, 0 );

    const int vias = bundle->ViaCount();

    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_CHECK( m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    m_router.StopRouting();

    BOOST_CHECK_EQUAL( m_iface.m_commits, 1 );
    BOOST_REQUIRE_EQUAL( (int) m_iface.m_boardVias.size(), vias );

    for( const RECORDING_IFACE::BOARD_VIA& via : m_iface.m_boardVias )
    {
        BOOST_CHECK( via.m_type == VIATYPE::THROUGH );
        BOOST_CHECK_EQUAL( via.m_top, F_Cu );
        BOOST_CHECK_EQUAL( via.m_bottom, B_Cu );
    }
}


/**
 * Band B with the layer pair F.Cu + In2.Cu on the board whose rules forbid blind and buried
 * vias: through vias, still tracks on F.Cu and In2.Cu only, clear of the B.Cu and In1.Cu
 * copper under the band.  Committed: through vias.
 */
BOOST_AUTO_TEST_CASE( ThroughViasWhenBlindForbidden )
{
    setUp( wxT( "braid_test4/braid_test4_through" ) );
    m_pair = std::make_pair( F_Cu, In2_Cu );

    const int in2 = m_iface.GetPNSLayerFromBoardLayer( In2_Cu );

    PNS::BRAID_PLACER*               placer = band( wxT( "J3" ), wxT( "J4" ) );
    const PNS::BRAID_BUNDLE*         bundle = placer->Bundle();
    const PNS::BRAID_PLACER::LAYERS& layers = placer->BundleLayers();

    picture( placer );

    BOOST_CHECK_EQUAL( layers.m_other, in2 );
    BOOST_CHECK( layers.m_viaType == VIATYPE::THROUGH );
    BOOST_CHECK( layers.m_blindRefused );
    BOOST_CHECK_EQUAL( layers.m_viaLayers.Start(), m_front );
    BOOST_CHECK_EQUAL( layers.m_viaLayers.End(), m_back );
    BOOST_CHECK( placer->LayerPairText().StartsWith( wxT( "F.Cu + In2.Cu, through vias" ) ) );
    BOOST_CHECK( bundleTrackLayers( *bundle ) == std::set<int>( { m_front, in2 } ) );
    BOOST_CHECK_GT( bundle->ViaCount(), 0 );
    BOOST_CHECK( bundle->Fits() );
    BOOST_CHECK_EQUAL( placer->BodyCollisions(), 0 );

    const int viaR = m_router.Sizes().ViaDiameter() / 2;

    for( const wxString& name : { wxT( "OBS_BB" ), wxT( "OBS_IN1B" ) } )
    {
        const PCB_TRACK* under = boardTrack( m_board.get(), name );
        BOOST_REQUIRE( under );

        for( const VECTOR2I& via : bundleVias( *bundle ) )
        {
            BOOST_CHECK_MESSAGE( fromCopper( under, via ) > viaR,
                                 "a through via at " << via << " stands on "
                                                     << name.ToStdString() );
        }
    }

    const int vias = bundle->ViaCount();

    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_CHECK( m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    m_router.StopRouting();

    BOOST_CHECK_EQUAL( m_iface.m_commits, 1 );
    BOOST_REQUIRE_EQUAL( (int) m_iface.m_boardVias.size(), vias );

    for( const RECORDING_IFACE::BOARD_VIA& via : m_iface.m_boardVias )
    {
        BOOST_CHECK( via.m_type == VIATYPE::THROUGH );
        BOOST_CHECK_EQUAL( via.m_top, F_Cu );
        BOOST_CHECK_EQUAL( via.m_bottom, B_Cu );
    }

    for( PCB_LAYER_ID layer : m_iface.m_segmentLayers )
        BOOST_CHECK( layer == F_Cu || layer == In2_Cu );
}


/**
 * The other layer changed while editing band A: the bundle rebuilds on the new pair at once,
 * and the change is one step of the edit history, undone and redone like any other.  Without
 * a layer pair the other layer is B.Cu (the fallback); +1 from In2.Cu cycles to B.Cu, and from
 * B.Cu, past F.Cu (the front), to In1.Cu.
 */
BOOST_AUTO_TEST_CASE( OtherLayerSwitchMidEdit )
{
    setUp( wxT( "braid_test4/braid_test4" ) );

    const int in1 = m_iface.GetPNSLayerFromBoardLayer( In1_Cu );
    const int in2 = m_iface.GetPNSLayerFromBoardLayer( In2_Cu );

    PNS::BRAID_PLACER* placer = band( wxT( "J1" ), wxT( "J2" ) );

    BOOST_CHECK_EQUAL( placer->BundleLayers().m_other, m_back );
    BOOST_CHECK( placer->BundleLayers().m_otherFrom == PNS::BRAID_PLACER::OTHER_FROM::FALLBACK );

    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_REQUIRE( placer->IsEditing() );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), 0 );

    // Kept alive by the edit history, so the pointer says "the very same bundle"
    const PNS::BRAID_BUNDLE* before = placer->Bundle();
    const int                viasBefore = placer->Bundle()->ViaCount();

    // The front layer is refused; In2.Cu is taken and rebuilds at once
    BOOST_CHECK( !placer->SetOtherLayer( m_front ) );
    BOOST_CHECK( !placer->SetOtherLayer( m_back ) );    // no change
    BOOST_CHECK_EQUAL( placer->UndoSteps(), 0 );
    BOOST_CHECK( placer->SetOtherLayer( in2 ) );

    BOOST_REQUIRE( placer->Bundle() );
    BOOST_CHECK( placer->Bundle() != before );
    BOOST_CHECK_EQUAL( placer->BundleLayers().m_other, in2 );
    BOOST_CHECK( placer->BundleLayers().m_otherFrom == PNS::BRAID_PLACER::OTHER_FROM::CHOSEN );
    BOOST_CHECK( placer->BundleLayers().m_viaType == VIATYPE::BLIND );
    BOOST_CHECK( bundleTrackLayers( *placer->Bundle() ) == std::set<int>( { m_front, in2 } ) );
    BOOST_CHECK_EQUAL( placer->BodyCollisions(), 0 );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), 1 );
    report( placer );
    picture( placer );

    // One undo step: back to B.Cu, the very bundle shown before
    BOOST_CHECK( placer->UndoEdit() );
    BOOST_CHECK_EQUAL( placer->BundleLayers().m_other, m_back );
    BOOST_CHECK( placer->Bundle() == before );
    BOOST_CHECK_EQUAL( placer->Bundle()->ViaCount(), viasBefore );
    BOOST_CHECK( !placer->ChosenOtherLayer() );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), 0 );

    BOOST_CHECK( placer->RedoEdit() );
    BOOST_CHECK_EQUAL( placer->BundleLayers().m_other, in2 );
    BOOST_CHECK( placer->BundleLayers().m_viaType == VIATYPE::BLIND );

    // Cycling: In2.Cu -> B.Cu -> (past F.Cu) In1.Cu, a step each
    BOOST_CHECK( placer->CycleOtherLayer( 1 ) );
    BOOST_CHECK_EQUAL( placer->BundleLayers().m_other, m_back );
    BOOST_CHECK( placer->BundleLayers().m_viaType == VIATYPE::THROUGH );
    BOOST_CHECK( placer->CycleOtherLayer( 1 ) );
    BOOST_CHECK_EQUAL( placer->BundleLayers().m_other, in1 );
    BOOST_CHECK( placer->CycleOtherLayer( -1 ) );
    BOOST_CHECK_EQUAL( placer->BundleLayers().m_other, m_back );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), 4 );

    m_router.AbortPlacement();
    m_router.StopRouting();
    BOOST_CHECK_EQUAL( m_iface.m_commits, 0 );
}


/**
 * Band D: J8's SMD pads are on B.Cu, which the bundle's front layer (F.Cu, J7's) does not reach.
 * Milestone 8: no longer refused.  Each net ends on B.Cu through a via near its pad, a short
 * B.Cu piece into it; nothing collides, and accepting commits those vias and B.Cu pieces.
 */
BOOST_AUTO_TEST_CASE( BandDEndsOnBackThroughVias )
{
    setUp( wxT( "braid_test4/braid_test4" ) );

    PNS::BRAID_PLACER* placer = band( wxT( "J7" ), wxT( "J8" ) );

    picture( placer );

    const PNS::BRAID_PLACER::LAYERS& layers = placer->BundleLayers();
    const PNS::BRAID_BUNDLE*         bundle = placer->Bundle();

    BOOST_CHECK_EQUAL( layers.m_front, m_front );
    BOOST_CHECK( layers.m_problems.empty() );
    BOOST_REQUIRE_EQUAL( layers.m_otherLayerPads.size(), 3 );
    BOOST_CHECK( layers.m_otherLayerPads.front().Contains( wxT( "J8" ) ) );

    BOOST_CHECK_EQUAL( placer->Collisions(), 0 );
    BOOST_CHECK( bundle->FanGaps().empty() );
    BOOST_CHECK_EQUAL( bundle->FanHops(), 3 );
    BOOST_CHECK( placer->CommitRefusal().IsEmpty() );

    for( const PNS::BRAID_BUNDLE::RUN& run : bundle->Runs() )
    {
        BOOST_CHECK( run.m_endFan == PNS::BRAID_BUNDLE::FAN_HOW::HOP );
        BOOST_REQUIRE_GE( run.m_pieces.size(), 3 );

        // The last piece runs on B.Cu into the pad, from a via near it
        const PNS::BRAID_BUNDLE::PIECE& via = run.m_pieces[run.m_pieces.size() - 2];
        BOOST_CHECK( via.m_kind == PNS::BRAID_BUNDLE::PIECE_KIND::VIA );
        BOOST_CHECK_EQUAL( run.m_pieces.back().m_layer, m_back );
        BOOST_CHECK_LT( ( via.m_pos - run.m_endPad ).EuclideanNorm(), pcbIUScale.mmToIU( 3 ) );
    }

    wxString fanout;

    for( const auto& [label, text] : placer->Status() )
    {
        if( label == wxT( "Fanout" ) )
            fanout = text;
    }

    BOOST_TEST_MESSAGE( "fanout: " << fanout.ToStdString() );
    BOOST_CHECK( fanout.Contains( wxT( "every pad reached" ) ) );

    const int vias = bundle->ViaCount();

    // Finishing the drawing starts editing; accepting commits it all, B.Cu pieces included
    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_REQUIRE( placer->IsEditing() );
    BOOST_CHECK( m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    m_router.StopRouting();

    BOOST_CHECK_EQUAL( m_iface.m_commits, 1 );
    BOOST_CHECK_EQUAL( m_iface.m_vias, vias );
    BOOST_CHECK( std::count( m_iface.m_segmentLayers.begin(), m_iface.m_segmentLayers.end(),
                             B_Cu ) >= 3 );
}


/// The natural spines on the four-layer board's bands A to D (BandBNaturalSpines).
BOOST_AUTO_TEST_CASE( NaturalSpines )
{
    using PnsBraidTestBoard::checkNaturalSpines;

    setUp( wxT( "braid_test4/braid_test4" ) );
    checkNaturalSpines( *this, wxT( "J1" ), wxT( "J2" ), 52 + 3.5 * 2.54, false );
    checkNaturalSpines( *this, wxT( "J3" ), wxT( "J4" ), 84 + 2.5 * 2.54, true );
    checkNaturalSpines( *this, wxT( "J5" ), wxT( "J6" ), 116 + 1.5 * 2.54, false );
    checkNaturalSpines( *this, wxT( "J7" ), wxT( "J8" ), 138 + 1.0 * 2.54, false );
}


BOOST_AUTO_TEST_SUITE_END()


/**
 * Milestone 8 on the 2-layer board, with the board edited: copper of another net put in a fan's
 * way, which the fan walks around (or takes another shape or layer around), and a pad walled in,
 * which no fan can reach: that net is left out, named, and the rest accepted.
 */
BOOST_FIXTURE_TEST_SUITE( PnsBraidFans, BRAID_TEST_BOARD_FIXTURE )


namespace
{

/// A track of net aNet (by name) on aLayer, put on the board; the router's world resynced.
void addTrack( BRAID_TEST_BOARD_FIXTURE& aF, const VECTOR2D& aA, const VECTOR2D& aB, double aWidth,
               PCB_LAYER_ID aLayer, const wxString& aNet )
{
    PCB_TRACK* track = new PCB_TRACK( aF.m_board.get() );

    track->SetStart( VECTOR2I( pcbIUScale.mmToIU( aA.x ), pcbIUScale.mmToIU( aA.y ) ) );
    track->SetEnd( VECTOR2I( pcbIUScale.mmToIU( aB.x ), pcbIUScale.mmToIU( aB.y ) ) );
    track->SetWidth( pcbIUScale.mmToIU( aWidth ) );
    track->SetLayer( aLayer );
    track->SetNet( aF.m_board->FindNet( aNet ) );
    aF.m_board->Add( track );
}


void resync( BRAID_TEST_BOARD_FIXTURE& aF )
{
    aF.m_router.ClearWorld();
    aF.m_router.SyncWorld();
}

} // namespace


/**
 * A short F.Cu track of net C1 across where A1's start fan would turn: the fan goes around it
 * (another shape, a hop or a walk); nothing collides.
 */
BOOST_AUTO_TEST_CASE( FanAroundTrackInTheWay )
{
    setUp();

    // A1 leaves J1 pad 1 (52, 52) and turns down to its lane: find that diagonal as the fan
    // makes it (it moved when the lanes went to the track pitch), then cross it
    VECTOR2D cross;

    {
        PNS::BRAID_PLACER*       first = band( wxT( "J1" ), wxT( "J2" ) );
        const PNS::BRAID_BUNDLE* plain = first->Bundle();
        const VECTOR2I           pad( pcbIUScale.mmToIU( 52 ), pcbIUScale.mmToIU( 52 ) );
        bool                     found = false;

        BOOST_REQUIRE( plain );

        for( const PNS::BRAID_BUNDLE::RUN& run : plain->Runs() )
        {
            if( run.m_startPad != pad )
                continue;

            for( const PNS::BRAID_BUNDLE::PIECE& piece : run.m_pieces )
            {
                if( !piece.m_fan || piece.m_kind != PNS::BRAID_BUNDLE::PIECE_KIND::TRACK )
                    continue;

                // The diagonal as the fan drew it: its chords (the arcs stand for them)
                const SHAPE_LINE_CHAIN& line = piece.m_chords.PointCount() > 0 ? piece.m_chords
                                                                                : piece.m_line;

                for( int k = 0; k < line.SegmentCount() && !found; k++ )
                {
                    const SEG seg = line.CSegment( k );

                    if( seg.A.x != seg.B.x && seg.A.y != seg.B.y )
                    {
                        cross = VECTOR2D( seg.Center() ) / 1e6;
                        found = true;
                    }
                }
            }
        }

        BOOST_REQUIRE_MESSAGE( found, "A1's start fan has a diagonal" );
        m_router.StopRouting();
    }

    addTrack( *this, cross + VECTOR2D( -0.5, -0.5 ), cross + VECTOR2D( 0.5, 0.5 ), 0.25, F_Cu,
              wxT( "C1" ) );
    addTrack( *this, cross + VECTOR2D( -0.5, 0.5 ), cross + VECTOR2D( 0.5, -0.5 ), 0.25, F_Cu,
              wxT( "C1" ) );
    resync( *this );

    PNS::BRAID_PLACER*       placer = band( wxT( "J1" ), wxT( "J2" ) );
    const PNS::BRAID_BUNDLE* bundle = placer->Bundle();

    picture( placer );

    BOOST_CHECK_EQUAL( placer->Collisions(), 0 );
    BOOST_CHECK( bundle->FanGaps().empty() );
    BOOST_CHECK( placer->CommitRefusal().IsEmpty() );

    int around = 0;

    for( const PNS::BRAID_BUNDLE::RUN& run : bundle->Runs() )
    {
        if( run.m_startFan != PNS::BRAID_BUNDLE::FAN_HOW::STRAIGHT )
        {
            around++;
            BOOST_TEST_MESSAGE( "net #" << run.m_net << " start fan "
                                        << (int) run.m_startFan << " (2 shaped, 3 hop, 5 walked)" );
        }
    }

    BOOST_CHECK_GE( around, 1 );
    m_router.StopRouting();
}


/**
 * A wall of net C1 on both layers across A1's way out of J1 pad 1, down to just above A2's: no
 * 45 degree piece gets past it.  A1 goes around its end, by a hop through B.Cu as it turns out
 * (a walk with PNS walkaround is the next resort); nothing collides, nothing is left out.
 */
BOOST_AUTO_TEST_CASE( FanAroundWallOnBothLayers )
{
    setUp();

    for( PCB_LAYER_ID layer : { F_Cu, B_Cu } )
        addTrack( *this, VECTOR2D( 55.0, 48.0 ), VECTOR2D( 55.0, 53.0 ), 0.25, layer, wxT( "C1" ) );

    resync( *this );

    PNS::BRAID_PLACER*       placer = band( wxT( "J1" ), wxT( "J2" ) );
    const PNS::BRAID_BUNDLE* bundle = placer->Bundle();

    picture( placer );

    BOOST_CHECK_EQUAL( placer->Collisions(), 0 );
    BOOST_CHECK( bundle->FanGaps().empty() );

    for( const PNS::BRAID_BUNDLE::RUN& run : bundle->Runs() )
    {
        BOOST_TEST_MESSAGE( "net #" << run.m_net << " start fan " << (int) run.m_startFan
                                    << " (1 straight, 2 shaped, 3 hop, 5 walked)" );
    }

    BOOST_TEST_MESSAGE( "walked: " << bundle->FanWalks() );
    BOOST_CHECK( bundle->RunOf( 0 )->m_startFan != PNS::BRAID_BUNDLE::FAN_HOW::STRAIGHT );
    m_router.StopRouting();
}


/**
 * J1 pad 1 walled in by an F.Cu ring of net C1: A1 cannot reach it.  A1 is left out at the
 * start and named; nothing drawn collides; accepting commits the rest, A1's copper stopping at
 * its lane's end (ratsnest to the pad).
 */
BOOST_AUTO_TEST_CASE( FanLeftOutWhenPadWalledIn )
{
    setUp();

    const std::vector<VECTOR2D> ring = { VECTOR2D( 50.2, 50.9 ), VECTOR2D( 53.8, 50.9 ),
                                         VECTOR2D( 53.8, 53.1 ), VECTOR2D( 50.2, 53.1 ) };

    for( size_t k = 0; k < ring.size(); k++ )
        addTrack( *this, ring[k], ring[( k + 1 ) % ring.size()], 0.25, F_Cu, wxT( "C1" ) );

    resync( *this );

    PNS::BRAID_PLACER*       placer = band( wxT( "J1" ), wxT( "J2" ) );
    const PNS::BRAID_BUNDLE* bundle = placer->Bundle();

    picture( placer );

    BOOST_CHECK_EQUAL( placer->Collisions(), 0 );
    BOOST_REQUIRE_EQUAL( bundle->FanGaps().size(), 1 );
    BOOST_CHECK( !bundle->FanGaps().front().m_atEnd );

    const std::vector<wxString> gaps = placer->FanGapText();
    BOOST_REQUIRE_EQUAL( gaps.size(), 1 );
    BOOST_CHECK( gaps.front().StartsWith( wxT( "A1: no clear path to its pad" ) ) );

    bool named = false;
    bool leftOut = false;

    for( const auto& [label, text] : placer->Status() )
    {
        named |= label == wxT( "Fanout" ) && text.Contains( wxT( "A1: no clear path to its pad" ) );
        leftOut |= label == wxT( "Left out" );
    }

    BOOST_CHECK( named );
    BOOST_CHECK( leftOut );
    BOOST_CHECK( placer->CommitRefusal().IsEmpty() );

    const VECTOR2I pad( pcbIUScale.mmToIU( 52 ), pcbIUScale.mmToIU( 52 ) );

    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_REQUIRE( placer->IsEditing() );
    BOOST_CHECK( m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    m_router.StopRouting();

    BOOST_CHECK_EQUAL( m_iface.m_commits, 1 );

    for( const SEG& seg : m_iface.m_segments )
        BOOST_CHECK( seg.A != pad && seg.B != pad );
}


/**
 * The fans are taken from the bundle before when a mid-spine edit leaves the ends alone: a
 * vertex in the middle of band A moved, both fans reused; the end moved, the end's fan built.
 */
BOOST_AUTO_TEST_CASE( FanReusedOnMidSpineEdit )
{
    setUp();

    PNS::BRAID_PLACER* placer = band( wxT( "J1" ), wxT( "J2" ) );

    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_REQUIRE( placer->IsEditing() );

    // Three points on the straight spine, the middle one moved: the first and last stretches,
    // where the fans are, stay as they were
    const VECTOR2I span = m_spineEnd - m_spineStart;

    BOOST_REQUIRE_GE( placer->InsertSpineVertex( m_spineStart + span / 4, pcbIUScale.mmToIU( 0.5 ) ), 1 );
    BOOST_REQUIRE_GE( placer->InsertSpineVertex( m_spineStart + span * 3 / 4, pcbIUScale.mmToIU( 0.5 ) ), 1 );

    const VECTOR2I mid = m_spineStart + span * 5 / 8;
    const int      vertex = placer->InsertSpineVertex( mid, pcbIUScale.mmToIU( 0.5 ) );

    BOOST_REQUIRE_GE( vertex, 1 );
    BOOST_REQUIRE( placer->MoveSpineVertex( vertex, mid + VECTOR2I( 0, pcbIUScale.mmToIU( 1 ) ) ) );
    BOOST_REQUIRE( placer->Bundle() );
    BOOST_CHECK( placer->Bundle()->FanReused( 0 ) );
    BOOST_CHECK( placer->Bundle()->FanReused( 1 ) );
    BOOST_CHECK_EQUAL( placer->Bundle()->FanProbeCount(), 0 );

    BOOST_REQUIRE( placer->MoveSpineVertex( (int) placer->Spine().size() - 1,
                                            m_spineEnd + VECTOR2I( 0, pcbIUScale.mmToIU( 0.5 ) ) ) );
    BOOST_REQUIRE( placer->Bundle() );
    BOOST_CHECK( placer->Bundle()->FanReused( 0 ) );
    BOOST_CHECK( !placer->Bundle()->FanReused( 1 ) );
    BOOST_CHECK_EQUAL( placer->Collisions(), 0 );

    m_router.AbortPlacement();
    m_router.StopRouting();
}


BOOST_AUTO_TEST_SUITE_END()


/**
 * Peel-offs on their own test board (qa/data/pcbnew/braid_peel, made by make_peel_board.py):
 * nets leaving the bundle along the way, each to its pad beside the spine, the rest closing
 * ranks and riding on to the end.
 */
BOOST_FIXTURE_TEST_SUITE( PnsBraidPeel, BRAID_TEST_BOARD_FIXTURE )


namespace
{

const wxString PEEL_BOARD = wxT( "braid_peel/braid_peel" );


/// The exits of the bundle on show, by net name: side and arclength, for the log.
void logExits( PNS::BRAID_PLACER* aPlacer )
{
    const PNS::BRAID_BUNDLE* bundle = aPlacer->Bundle();

    for( const PNS::BRAID_BUNDLE::EXIT& e : bundle->Exits() )
    {
        BOOST_TEST_MESSAGE( "exit " << aPlacer->NetName( e.m_net ) << " "
                            << PNS::BRAID_EXITS::SideName( e.m_side ) << " at "
                            << e.m_s / 1e6 << " mm, drawn " << e.m_drawn << ", how "
                            << (int) e.m_how );
    }
}


/// The side net aName leaves by in the bundle on show (END when it rides on).
PNS::BRAID_EXITS::SIDE sideOf( PNS::BRAID_PLACER* aPlacer, const wxString& aName )
{
    for( int i = 0; i < (int) aPlacer->BundleNets().size(); i++ )
    {
        if( aPlacer->NetName( i ) != aName )
            continue;

        const PNS::BRAID_BUNDLE::EXIT* e = aPlacer->Bundle()->ExitOf( i );
        return e ? e->m_side : PNS::BRAID_EXITS::SIDE::END;
    }

    BOOST_ERROR( "no net " << aName );
    return PNS::BRAID_EXITS::SIDE::END;
}

} // namespace


BOOST_AUTO_TEST_CASE( BusBand )
{
    setUp( PEEL_BOARD );

    PNS::BRAID_PLACER*       placer = band( wxT( "J1" ), wxT( "J2" ) );
    const PNS::BRAID_BUNDLE* bundle = placer->Bundle();

    logExits( placer );
    picture( placer );

    using SIDE = PNS::BRAID_EXITS::SIDE;

    for( const char* net : { "P1", "P2", "P3" } )
        BOOST_CHECK( sideOf( placer, net ) == SIDE::LEFT );

    for( const char* net : { "P8", "P9", "P10" } )
        BOOST_CHECK( sideOf( placer, net ) == SIDE::RIGHT );

    for( const char* net : { "P4", "P5", "P6", "P7" } )
        BOOST_CHECK( sideOf( placer, net ) == SIDE::END );

    BOOST_CHECK( bundle->ExitProblems().empty() );
    BOOST_CHECK( bundle->FanGaps().empty() );
    BOOST_CHECK_EQUAL( placer->Collisions(), 0 );
    BOOST_CHECK_EQUAL( placer->ConnectedNets(), 10 );

    // Accepted, in one go
    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_CHECK( placer->IsEditing() );
    BOOST_CHECK( placer->CommitRefusal().IsEmpty() );
    BOOST_CHECK( m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    m_router.StopRouting();
    BOOST_CHECK_EQUAL( m_iface.m_commits, 1 );
}



BOOST_AUTO_TEST_CASE( CrossingBand )
{
    setUp( PEEL_BOARD );

    PNS::BRAID_PLACER* placer = band( wxT( "J3" ), wxT( "J4" ) );

    logExits( placer );
    picture( placer );

    // Q4, from the middle, crosses Q1-Q3 in a stage that ends before it leaves on the left
    const PNS::BRAID_BUNDLE* bundle = placer->Bundle();

    BOOST_CHECK( sideOf( placer, wxT( "Q4" ) ) == PNS::BRAID_EXITS::SIDE::LEFT );
    BOOST_REQUIRE_EQUAL( bundle->Exits().size(), 1 );
    BOOST_REQUIRE_EQUAL( bundle->Windows().size(), 1 );
    BOOST_CHECK_LT( bundle->Windows().front().m_s1, bundle->Exits().front().m_s );
    BOOST_CHECK( bundle->ExitProblems().empty() );
    BOOST_CHECK_EQUAL( placer->ConnectedNets(), 6 );
    BOOST_CHECK_EQUAL( placer->Collisions(), 0 );
    m_router.StopRouting();
}


BOOST_AUTO_TEST_CASE( InsideBand )
{
    setUp( PEEL_BOARD );

    PNS::BRAID_PLACER* placer = band( wxT( "J5" ), wxT( "J6" ) );

    logExits( placer );
    picture( placer );

    // B.Cu under the bundle leaves room for R4's stage only near the end: R4 would leave from
    // inside the bundle; it is reported, in words, and left out at its exit, nothing drawn
    // through the other lanes; the rest is accepted
    const PNS::BRAID_BUNDLE* bundle = placer->Bundle();
    int                      inside = 0;

    for( const PNS::BRAID_EXITS::PROBLEM& p : bundle->ExitProblems() )
        inside += p.m_kind == PNS::BRAID_EXITS::PROBLEM_KIND::INSIDE;

    BOOST_CHECK_EQUAL( inside, 1 );
    BOOST_REQUIRE_EQUAL( bundle->Exits().size(), 1 );
    BOOST_CHECK( !bundle->Exits().front().m_drawn );

    bool said = false;

    for( const auto& [at, text] : placer->ExitProblemText() )
    {
        BOOST_TEST_MESSAGE( "exit problem: " << text );
        said |= text.Contains( wxT( "R4 would have to leave from inside the bundle: R1, R2 and "
                                    "R3 are outside it" ) );
    }

    BOOST_CHECK( said );
    BOOST_CHECK_EQUAL( placer->Collisions(), 0 );
    BOOST_CHECK_EQUAL( placer->ConnectedNets(), 4 );
    BOOST_CHECK( placer->CommitRefusal().IsEmpty() );
    m_router.StopRouting();
}


BOOST_AUTO_TEST_CASE( HopAndWalledBand )
{
    setUp( PEEL_BOARD );

    PNS::BRAID_PLACER* placer = band( wxT( "J7" ), wxT( "J8" ) );

    logExits( placer );
    picture( placer );

    // S4's peel hops the F.Cu wall through B.Cu; S3's pad is walled in on both layers: left out
    // at its exit, named; nothing collides, and accepting is not refused for it
    const PNS::BRAID_BUNDLE* bundle = placer->Bundle();

    BOOST_CHECK( sideOf( placer, wxT( "S4" ) ) == PNS::BRAID_EXITS::SIDE::RIGHT );
    BOOST_CHECK( sideOf( placer, wxT( "S3" ) ) == PNS::BRAID_EXITS::SIDE::RIGHT );

    for( const PNS::BRAID_BUNDLE::EXIT& e : bundle->Exits() )
    {
        if( placer->NetName( e.m_net ) == wxT( "S4" ) )
            BOOST_CHECK( e.m_how == PNS::BRAID_BUNDLE::FAN_HOW::HOP );
        else
            BOOST_CHECK( e.m_how == PNS::BRAID_BUNDLE::FAN_HOW::NONE );
    }

    BOOST_REQUIRE_EQUAL( bundle->FanGaps().size(), 1 );
    BOOST_CHECK( bundle->FanGaps().front().m_peel );
    BOOST_CHECK_EQUAL( placer->Collisions(), 0 );
    BOOST_CHECK_EQUAL( placer->ConnectedNets(), 3 );
    BOOST_CHECK( placer->CommitRefusal().IsEmpty() );
    m_router.StopRouting();
}



/**
 * A castellated header: each net has two pads on J9.  The far end is J10, never the twin on the
 * start pad's own part, with peel-offs on or off; every net connected, and the status says so
 * first.
 */
BOOST_AUTO_TEST_CASE( TwinPadsGoToTheFarEnd )
{
    setUp( PEEL_BOARD );

    for( bool peel : { true, false } )
    {
        BOOST_TEST_CONTEXT( "peel-offs " << peel )
        {
            PNS::BRAID_PLACER* placer = band( wxT( "J9" ), wxT( "J10" ) );

            if( !peel )
            {
                BOOST_CHECK( placer->SetPeelOffs( false ) );
                m_router.Move( m_spineEnd, nullptr );
            }

            BOOST_REQUIRE( placer->Bundle() );
            BOOST_REQUIRE_EQUAL( placer->Destinations().size(), 4 );

            for( const PNS::BRAID_PLACER::DESTINATION& d : placer->Destinations() )
            {
                BOOST_REQUIRE( d.m_pad && d.m_pad->Parent() );
                const PAD* pad = static_cast<const PAD*>( d.m_pad->Parent() );
                BOOST_CHECK_EQUAL( pad->GetParentFootprint()->GetReference(), wxT( "J10" ) );
            }

            BOOST_CHECK_EQUAL( placer->ConnectedNets(), 4 );
            BOOST_CHECK_EQUAL( placer->Collisions(), 0 );

            const auto status = placer->Status();
            BOOST_REQUIRE( !status.empty() );
            BOOST_CHECK_EQUAL( status.front().first, wxT( "Connected" ) );
            BOOST_CHECK_EQUAL( status.front().second, wxT( "4 of 4 nets connected" ) );

            m_router.StopRouting();
        }
    }
}


/**
 * The bus drawn only halfway, past U1: P1-P3 leave there; the rest end at pads the spine passes
 * nowhere near, said in words ("not reached"), not drawn across the board.
 */
BOOST_AUTO_TEST_CASE( DestinationsNotReached )
{
    setUp( PEEL_BOARD );

    PNS::BRAID_PLACER* placer = band( wxT( "J1" ), wxT( "J2" ) );

    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_REQUIRE( placer->IsEditing() );

    const VECTOR2I half( pcbIUScale.mmToIU( 105 ), m_spineStart.y );

    BOOST_REQUIRE( placer->SetSpine( { m_spineStart, half } ) );
    BOOST_REQUIRE( placer->Bundle() );

    BOOST_CHECK_EQUAL( placer->Bundle()->Runs().size(), 3 );
    BOOST_CHECK_EQUAL( placer->NotReached().size(), 7 );
    BOOST_CHECK_EQUAL( placer->ConnectedNets(), 3 );
    BOOST_CHECK_EQUAL( placer->Collisions(), 0 );

    const wxString text = placer->DestinationText();

    BOOST_TEST_MESSAGE( "destinations: " << text );
    BOOST_CHECK( text.Contains( wxT( "P10 ends at U2 pad 1" ) ) );
    BOOST_CHECK( text.Contains( wxT( "not reached" ) ) );
    BOOST_CHECK( placer->Status().front().second == wxT( "3 of 10 nets connected" ) );

    m_router.AbortPlacement();
    m_router.StopRouting();
}



namespace
{

/// Net aName's exit in the bundle on show, or null.
const PNS::BRAID_BUNDLE::EXIT* exitNamed( PNS::BRAID_PLACER* aPlacer, const wxString& aName )
{
    for( int i = 0; i < (int) aPlacer->BundleNets().size(); i++ )
    {
        if( aPlacer->NetName( i ) == aName )
            return aPlacer->Bundle()->ExitOf( i );
    }

    return nullptr;
}


PNS::NET_HANDLE netNamed( PNS::BRAID_PLACER* aPlacer, const wxString& aName )
{
    for( int i = 0; i < (int) aPlacer->BundleNets().size(); i++ )
    {
        if( aPlacer->NetName( i ) == aName )
            return aPlacer->BundleNets()[i];
    }

    return nullptr;
}

} // namespace


/**
 * The peel handle: P1's exit dragged along the spine is one edit step, the bundle following
 * every frame; undone, the exit is back.  Dragged past its side's last legal spot toward the
 * end, P1 rides to the end; undone again.  Escape mid-drag puts it back.
 */
BOOST_AUTO_TEST_CASE( PeelHandleIsOneEditStep )
{
    setUp( PEEL_BOARD );

    PNS::BRAID_PLACER* placer = band( wxT( "J1" ), wxT( "J2" ) );

    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_REQUIRE( placer->IsEditing() );

    const std::vector<PNS::BRAID_PLACER::PEEL_HANDLE> handles = placer->PeelHandles();
    BOOST_REQUIRE_EQUAL( handles.size(), 6 );

    const PNS::NET_HANDLE p1 = netNamed( placer, wxT( "P1" ) );
    const double          s0 = exitNamed( placer, wxT( "P1" ) )->m_s;
    const int             undos = placer->UndoSteps();

    // The handle is off the bundle's lane-0 edge, near where P1 leaves
    const PNS::BRAID_PLACER::PEEL_HANDLE* h = nullptr;

    for( const auto& handle : handles )
        h = handle.m_net == p1 ? &handle : h;

    BOOST_REQUIRE( h );
    BOOST_CHECK( h->m_side == PNS::BRAID_EXITS::SIDE::LEFT );
    BOOST_CHECK_LT( h->m_hi, placer->Bundle()->Length() );

    // Drag it 2 mm earlier, a frame per 0.1 mm, the cursor wobbling off the spine (later, it
    // would stop a peel length short of P2's exit)
    BOOST_REQUIRE( placer->BeginEditStep() );
    BOOST_REQUIRE( placer->BeginPeelDrag( p1 ) );

    const PNS::BRAID_BUNDLE* base = placer->Bundle();
    double                   worstMs = 0.0;

    for( int k = 1; k <= 20; k++ )
    {
        const VECTOR2I at = base->PointAt( s0 - pcbIUScale.mmToIU( 0.1 ) * k,
                                           -pcbIUScale.mmToIU( 2.0 + 0.1 * ( k % 3 ) ) );
        const auto     t0 = std::chrono::steady_clock::now();

        placer->DragPeelTo( at );
        worstMs = std::max( worstMs, std::chrono::duration<double, std::milli>(
                                             std::chrono::steady_clock::now() - t0 ).count() );
    }

    placer->EndPeelDrag( true );
    BOOST_CHECK( placer->EndEditStep() );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), undos + 1 );

    BOOST_TEST_MESSAGE( "bus band peel drag: worst frame " << worstMs << " ms" );

    BOOST_REQUIRE( exitNamed( placer, wxT( "P1" ) ) );

    const double s1 = exitNamed( placer, wxT( "P1" ) )->m_s;
    BOOST_CHECK_CLOSE( s0 - s1, pcbIUScale.mmToIU( 2.0 ), 12.0 );
    BOOST_CHECK_EQUAL( placer->Collisions(), 0 );

    // Its side's order is kept: P2 still after it
    BOOST_REQUIRE( exitNamed( placer, wxT( "P2" ) ) );
    BOOST_CHECK_GE( exitNamed( placer, wxT( "P2" ) )->m_s, s1 );

    BOOST_REQUIRE( placer->UndoEdit() );
    BOOST_REQUIRE( exitNamed( placer, wxT( "P1" ) ) );
    BOOST_CHECK_CLOSE( exitNamed( placer, wxT( "P1" ) )->m_s, s0, 1e-9 );

    // To the end: P1 rides on, one step; undone
    BOOST_REQUIRE( placer->BeginEditStep() );
    BOOST_REQUIRE( placer->BeginPeelDrag( p1 ) );
    placer->DragPeelTo( placer->Bundle()->PointAt( placer->Bundle()->Length(), 0 ) );
    BOOST_CHECK( placer->PeelDragAtEnd() );
    placer->EndPeelDrag( true );
    BOOST_CHECK( placer->EndEditStep() );
    BOOST_CHECK( exitNamed( placer, wxT( "P1" ) ) == nullptr );
    BOOST_CHECK( placer->UndoEdit() );
    BOOST_REQUIRE( exitNamed( placer, wxT( "P1" ) ) );

    // Cancelled mid-drag: nothing changes, no step
    const int steps = placer->UndoSteps();

    BOOST_REQUIRE( placer->BeginEditStep() );
    BOOST_REQUIRE( placer->BeginPeelDrag( p1 ) );
    placer->DragPeelTo( placer->Bundle()->PointAt( s0 + pcbIUScale.mmToIU( 1.5 ),
                                                   -pcbIUScale.mmToIU( 2 ) ) );
    placer->EndPeelDrag( false );
    placer->CancelEditStep();
    BOOST_CHECK_EQUAL( placer->UndoSteps(), steps );
    BOOST_REQUIRE( exitNamed( placer, wxT( "P1" ) ) );
    BOOST_CHECK_CLOSE( exitNamed( placer, wxT( "P1" ) )->m_s, s0, 1e-9 );

    m_router.AbortPlacement();
    m_router.StopRouting();
}


/**
 * Peel-offs off is the bundle of before: on band A of the 2-layer board (every net to the end
 * anyway) the bundle on and off is the same, digest for digest; on the bus, off, no net leaves.
 */
BOOST_AUTO_TEST_CASE( PeelOffsOffIsToday )
{
    setUp();

    PNS::BRAID_PLACER* placer = band( wxT( "J1" ), wxT( "J2" ) );
    const std::string  on = BRAID_QA::DigestText( *placer->Bundle() );

    BOOST_CHECK( !placer->Bundle()->PeelsOff() );
    BOOST_CHECK( placer->SetPeelOffs( false ) );
    BOOST_REQUIRE( m_router.Move( m_spineEnd, nullptr ) );
    BOOST_CHECK_EQUAL( BRAID_QA::DigestText( *placer->Bundle() ), on );
    m_router.StopRouting();

    setUp( PEEL_BOARD );
    placer = band( wxT( "J1" ), wxT( "J2" ) );
    BOOST_CHECK( placer->Bundle()->PeelsOff() );
    BOOST_CHECK( placer->SetPeelOffs( false ) );
    BOOST_REQUIRE( m_router.Move( m_spineEnd, nullptr ) );
    BOOST_CHECK( !placer->Bundle()->PeelsOff() );
    BOOST_CHECK( placer->Bundle()->Exits().empty() );
    m_router.StopRouting();
}



BOOST_AUTO_TEST_SUITE_END()


/**
 * The trial on real boards, cut down to the footprints involved (qa/data/pcbnew/braid_trial,
 * made by make_pads_board.py): getting into the pads at the ends.
 */
BOOST_FIXTURE_TEST_SUITE( PnsBraidPadsBoard, BRAID_TEST_BOARD_FIXTURE )


/**
 * (Trial 12) Band V: ten nets onto an FPC-like row on B.Cu only, 0.5 mm apart, other copper
 * either side of the way in.  Every net changes layer near the pads; one row of vias a via pitch
 * apart would not fit between the walls, so the via fan staggers them in two rows.  Every net is
 * connected, nothing collides.
 */
BOOST_AUTO_TEST_CASE( ViaFanOntoBackPads )
{
    setUp( wxT( "braid_trial/pads_board" ) );

    PNS::BRAID_PLACER* placer = band( wxT( "J1" ), wxT( "J2" ) );

    picture( placer );

    const PNS::BRAID_BUNDLE* bundle = placer->Bundle();

    BOOST_REQUIRE( bundle );
    BOOST_CHECK_EQUAL( bundle->FanGaps().size(), 0 );
    BOOST_CHECK_EQUAL( placer->Collisions(), 0 );
    BOOST_CHECK_EQUAL( placer->ConnectedNets(), 10 );
    BOOST_CHECK_GE( bundle->ViaFanRows(), 2 );
    BOOST_CHECK_EQUAL( bundle->ViaFanVias(), 10 );

    m_router.AbortPlacement();
    m_router.StopRouting();
}


/**
 * (Trial 11) Band D: four differential pairs (D0_P/D0_N ..), the pairs' order changed at the
 * end.  The placer finds the pairs as KiCad does, by their names; each pair is planned as one
 * unit, every net connected, and the status gives each pair's skew.
 */
BOOST_AUTO_TEST_CASE( PairsFoundAndKept )
{
    setUp( wxT( "braid_trial/pads_board" ) );

    PNS::BRAID_PLACER* placer = band( wxT( "J3" ), wxT( "J4" ) );

    picture( placer );

    const PNS::BRAID_BUNDLE* bundle = placer->Bundle();

    BOOST_REQUIRE( bundle );
    BOOST_CHECK_EQUAL( placer->Pairs().size(), 4 );
    BOOST_CHECK_EQUAL( bundle->Plan()->PairsKept().size(), 4 );
    BOOST_CHECK_EQUAL( placer->Collisions(), 0 );
    BOOST_CHECK_EQUAL( placer->ConnectedNets(), 8 );

    for( const auto& [p, n] : placer->Pairs() )
        BOOST_CHECK_EQUAL( bundle->Plan()->Dives( p ), bundle->Plan()->Dives( n ) );

    BOOST_TEST_MESSAGE( "pairs: " << placer->PairText() );
    BOOST_CHECK( placer->PairText().Contains( wxT( "skew" ) ) );

    m_router.AbortPlacement();
    m_router.StopRouting();
}


/**
 * (Trial 10a) Band F: two rows facing each other 9 mm apart, in the same order: no body, each
 * net one curve from pad to pad, every net connected, nothing colliding.
 */
BOOST_AUTO_TEST_CASE( FacingRowsOnTheBoard )
{
    setUp( wxT( "braid_trial/pads_board" ) );

    PNS::BRAID_PLACER* placer = band( wxT( "J5" ), wxT( "J6" ) );

    picture( placer );

    const PNS::BRAID_BUNDLE* bundle = placer->Bundle();

    BOOST_REQUIRE( bundle );
    BOOST_CHECK( bundle->Direct() );
    BOOST_CHECK_EQUAL( placer->Collisions(), 0 );
    BOOST_CHECK_EQUAL( placer->ConnectedNets(), 8 );
    BOOST_CHECK( placer->CommitRefusal().IsEmpty() );

    m_router.AbortPlacement();
    m_router.StopRouting();
}


/**
 * (Trial 9) Band V again, the whole bundle changing to B.Cu half way: every net vias down in one
 * row there, and the end fan runs on B.Cu straight into the pads, no via near them.  Undo takes
 * the change back.
 */
BOOST_AUTO_TEST_CASE( LayerChangeOnTheBoard )
{
    setUp( wxT( "braid_trial/pads_board" ) );

    PNS::BRAID_PLACER* placer = band( wxT( "J1" ), wxT( "J2" ) );

    BOOST_REQUIRE( placer->Bundle() );
    const int viasBefore = placer->Bundle()->ViaCount();

    BOOST_REQUIRE( placer->SetLayerChange( pcbIUScale.mmToIU( 20 ) ) );

    picture( placer );

    const PNS::BRAID_BUNDLE* bundle = placer->Bundle();

    BOOST_REQUIRE( bundle );
    BOOST_REQUIRE( bundle->LayerChange() );
    report( placer );
    BOOST_CHECK_EQUAL( placer->Collisions(), 0 );
    BOOST_CHECK_EQUAL( placer->ConnectedNets(), 10 );
    BOOST_CHECK_EQUAL( bundle->ViaFanVias(), 0 );
    BOOST_CHECK_EQUAL( bundle->ViaCount(), 10 );

    for( const auto& [label, text] : placer->Status() )
        BOOST_TEST_MESSAGE( "status " << label << ": " << text );

    BOOST_TEST_MESSAGE( "vias: " << viasBefore << " by the via fan, " << bundle->ViaCount()
                        << " with the layer change" );

    BOOST_CHECK( !placer->SetLayerChange( pcbIUScale.mmToIU( 20 ) ) );
    BOOST_CHECK( placer->SetLayerChange( std::nullopt ) );
    BOOST_REQUIRE( placer->Bundle() );
    BOOST_CHECK( !placer->Bundle()->LayerChange() );

    m_router.AbortPlacement();
    m_router.StopRouting();
}


/**
 * The via fan's numbers change the bundle in hand: band V's end on B.Cu only is reached by the
 * via fan in two staggered rows; one row lays its vias in one row, and the via fan off finds each
 * net's via on its own (no rows planned).  Undone, the two rows come back.
 */
BOOST_AUTO_TEST_CASE( ViaFanParamsLive )
{
    setUp( wxT( "braid_trial/pads_board" ) );

    PNS::BRAID_PLACER* placer = band( wxT( "J1" ), wxT( "J2" ) );

    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_REQUIRE( placer->IsEditing() );
    BOOST_REQUIRE( placer->Bundle() );

    const int fanVias = placer->Bundle()->ViaFanVias();
    BOOST_REQUIRE_GT( fanVias, 0 );
    BOOST_REQUIRE_EQUAL( placer->Bundle()->ViaFanRows(), 2 );

    BOOST_REQUIRE( placer->SetViaFanRows( 1 ) );
    BOOST_REQUIRE( placer->Bundle() );
    BOOST_CHECK_EQUAL( placer->Bundle()->ViaFanRows(), 1 );
    BOOST_CHECK( !placer->SetViaFanRows( 1 ) );
    BOOST_CHECK( !placer->SetViaFanRows( 0 ) );    // clamped to one: no change

    BOOST_REQUIRE( placer->SetViaFan( false ) );
    BOOST_REQUIRE( placer->Bundle() );
    BOOST_CHECK_EQUAL( placer->Bundle()->ViaFanRows(), 0 );

    BOOST_REQUIRE( placer->UndoEdit() );
    BOOST_REQUIRE( placer->UndoEdit() );
    BOOST_CHECK( placer->FanParams().m_viaFan );
    BOOST_CHECK_EQUAL( placer->Bundle()->ViaFanRows(), 2 );
    BOOST_CHECK_EQUAL( placer->Bundle()->ViaFanVias(), fanVias );

    m_router.AbortPlacement();
    m_router.StopRouting();
}


/**
 * A layer change while editing is one edit step: undo takes it away (the very bundle shown
 * before it comes back, no rebuild), redo brings it again, a move is another step, and taking it
 * away is a step too.  Inside an open step (a drag of its pill) every move is one step together,
 * and cancelling the step puts the change back where it was.
 */
BOOST_AUTO_TEST_CASE( LayerChangeIsOneEditStep )
{
    setUp( wxT( "braid_trial/pads_board" ) );

    PNS::BRAID_PLACER* placer = band( wxT( "J1" ), wxT( "J2" ) );

    BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
    BOOST_REQUIRE( placer->IsEditing() );
    BOOST_REQUIRE( placer->Bundle() );

    const PNS::BRAID_BUNDLE* plain = placer->Bundle();
    const int                vias = plain->ViaCount();
    const int                steps = placer->UndoSteps();

    BOOST_REQUIRE( placer->SetLayerChange( pcbIUScale.mmToIU( 20 ) ) );
    BOOST_REQUIRE( placer->Bundle() && placer->Bundle()->LayerChange() );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), steps + 1 );

    const PNS::BRAID_BUNDLE* changed = placer->Bundle();
    const double             at = *changed->LayerChange();

    // Undone: no change, the bundle shown before
    BOOST_REQUIRE( placer->UndoEdit() );
    BOOST_CHECK( !placer->LayerChangeAsked() );
    BOOST_REQUIRE( placer->Bundle() );
    BOOST_CHECK( !placer->Bundle()->LayerChange() );
    BOOST_CHECK_EQUAL( placer->Bundle(), plain );
    BOOST_CHECK_EQUAL( placer->Bundle()->ViaCount(), vias );

    // Redone: the change again, the very bundle
    BOOST_REQUIRE( placer->RedoEdit() );
    BOOST_REQUIRE( placer->LayerChangeAsked() );
    BOOST_CHECK_EQUAL( placer->Bundle(), changed );
    BOOST_CHECK_CLOSE( *placer->Bundle()->LayerChange(), at, 1e-6 );

    // A drag of its pill: every frame inside one step; cancelled, back where it was
    BOOST_REQUIRE( placer->BeginEditStep() );

    for( int mm = 21; mm <= 25; mm++ )
        BOOST_CHECK( placer->SetLayerChange( pcbIUScale.mmToIU( mm ) ) );

    BOOST_CHECK_EQUAL( placer->UndoSteps(), steps + 1 );
    placer->CancelEditStep();
    BOOST_REQUIRE( placer->LayerChangeAsked() );
    BOOST_CHECK_CLOSE( *placer->LayerChangeAsked(), pcbIUScale.mmToIU( 20 ), 1e-6 );

    // Dragged and let go: one step for the whole drag
    BOOST_REQUIRE( placer->BeginEditStep() );

    for( int mm = 21; mm <= 25; mm++ )
        placer->SetLayerChange( pcbIUScale.mmToIU( mm ) );

    BOOST_CHECK( placer->EndEditStep() );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), steps + 2 );

    // Taken away (a double-click on the pill): a step; undone, back at 25 mm
    BOOST_REQUIRE( placer->SetLayerChange( std::nullopt ) );
    BOOST_CHECK_EQUAL( placer->UndoSteps(), steps + 3 );
    BOOST_REQUIRE( placer->UndoEdit() );
    BOOST_REQUIRE( placer->LayerChangeAsked() );
    BOOST_CHECK_CLOSE( *placer->LayerChangeAsked(), pcbIUScale.mmToIU( 25 ), 1e-6 );

    // Two more undos: back to 20 mm, then to none
    BOOST_REQUIRE( placer->UndoEdit() );
    BOOST_CHECK_CLOSE( *placer->LayerChangeAsked(), pcbIUScale.mmToIU( 20 ), 1e-6 );
    BOOST_REQUIRE( placer->UndoEdit() );
    BOOST_CHECK( !placer->LayerChangeAsked() );

    m_router.AbortPlacement();
    m_router.StopRouting();
}


BOOST_AUTO_TEST_SUITE_END()
