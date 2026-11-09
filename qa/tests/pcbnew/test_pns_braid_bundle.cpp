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

#include <geometry/seg.h>

#include <router/pns_braid_bundle.h>
#include <router/pns_braid_placer.h>
#include <router/pns_itemset.h>
#include <router/pns_kicad_iface.h>
#include <router/pns_node.h>
#include <router/pns_router.h>
#include <router/pns_routing_settings.h>
#include <router/pns_segment.h>
#include <router/pns_sizes_settings.h>
#include <router/pns_via.h>

#include <algorithm>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <vector>


/**
 * Braid router, milestone 3: the static bundle.
 *
 * The builder cases check what the milestone is for: every net's run is connected from its
 * start pad to its end pad with a via at every layer change, the vias are the plan's, and no
 * two nets on the same layer come closer than track width plus clearance anywhere along the
 * bundle (the straight pieces from and to the pads excepted; real fanout is milestone 8).
 */
namespace
{

using BUNDLE = PNS::BRAID_BUNDLE;

const int FRONT = 0;
const int BACK = 1;


int mm( double aMm )
{
    return pcbIUScale.mmToIU( aMm );
}


BUNDLE::PARAMS params()
{
    BUNDLE::PARAMS p;
    p.m_trackWidth = mm( 0.2 );
    p.m_clearance = mm( 0.2 );
    p.m_viaDiameter = mm( 0.6 );
    p.m_viaDrill = mm( 0.3 );
    p.m_frontLayer = FRONT;
    p.m_backLayer = BACK;
    return p;
}


VECTOR2D unitOf( const VECTOR2I& aV )
{
    VECTOR2D v( aV );
    return v / v.EuclideanNorm();
}


/**
 * Pads for a spine: start pads 3 mm behind the spine start, spread 1 mm apart across the first
 * direction in aStart's order; end pads 3 mm past the spine end, spread across the last
 * direction in aTarget's order.  Across means along the left normal, so lane 0 is rightmost.
 */
void padsFor( const std::vector<VECTOR2I>& aSpine, const std::vector<int>& aStart,
              const std::vector<int>& aTarget, std::vector<BUNDLE::PAD_END>& aStarts,
              std::vector<BUNDLE::PAD_END>& aEnds )
{
    auto place =
            [&]( const VECTOR2I& aOrigin, const VECTOR2D& aT, double aBack,
                 const std::vector<int>& aOrder, std::vector<BUNDLE::PAD_END>& aOut )
            {
                VECTOR2D n( -aT.y, aT.x );
                double   centre = ( aOrder.size() - 1 ) / 2.0;

                for( size_t i = 0; i < aOrder.size(); i++ )
                {
                    VECTOR2D p = VECTOR2D( aOrigin ) + aT * aBack + n * ( ( i - centre ) * mm( 1 ) );
                    aOut.push_back( { VECTOR2I( KiROUND( p.x ), KiROUND( p.y ) ), aOrder[i] } );
                }
            };

    aStarts.clear();
    aEnds.clear();
    place( aSpine.front(), unitOf( aSpine[1] - aSpine[0] ), -mm( 3 ), aStart, aStarts );
    place( aSpine.back(), unitOf( aSpine.back() - aSpine[aSpine.size() - 2] ), mm( 3 ), aTarget,
           aEnds );
}


struct LAID_SEG
{
    int  m_net;
    int  m_layer;
    SEG  m_seg;
};


struct LAID_VIA
{
    int      m_net;
    VECTOR2I m_pos;
};


/**
 * Every check the milestone promises, on one bundle.  aMinGap reports the smallest
 * same-layer distance seen between different nets' tracks.
 */
void checkBundle( const BUNDLE& aBundle, const std::vector<BUNDLE::PAD_END>& aStarts,
                  const std::vector<BUNDLE::PAD_END>& aEnds, const BUNDLE::PARAMS& aParams )
{
    BOOST_REQUIRE( aBundle.IsValid() );
    BOOST_REQUIRE( aBundle.Plan() );
    BOOST_CHECK_MESSAGE( aBundle.Fits(), "the bundle had to squeeze or sharpen a corner" );

    const PNS::BRAID_PLAN& plan = *aBundle.Plan();

    BOOST_CHECK_EQUAL( aBundle.ViaCount(), plan.ViaCount() );
    BOOST_REQUIRE_EQUAL( aBundle.Runs().size(), aStarts.size() );

    std::map<int, VECTOR2I> startOf;
    std::map<int, VECTOR2I> endOf;

    for( const BUNDLE::PAD_END& pad : aStarts )
        startOf[pad.m_net] = pad.m_pos;

    for( const BUNDLE::PAD_END& pad : aEnds )
        endOf[pad.m_net] = pad.m_pos;

    std::vector<LAID_SEG> segs;
    std::vector<LAID_VIA> vias;

    for( const BUNDLE::RUN& run : aBundle.Runs() )
    {
        BOOST_TEST_CONTEXT( "net " << run.m_net )
        {
            const std::vector<BUNDLE::PIECE>& pieces = run.m_pieces;

            BOOST_REQUIRE( !pieces.empty() );
            BOOST_CHECK( run.m_startPad == startOf[run.m_net] );
            BOOST_CHECK( run.m_endPad == endOf[run.m_net] );

            // Track, via, track, ...: starting and ending on the front layer at the pads
            BOOST_REQUIRE( pieces.size() % 2 == 1 );
            BOOST_REQUIRE( pieces.front().m_kind == BUNDLE::PIECE_KIND::TRACK );
            BOOST_REQUIRE( pieces.back().m_kind == BUNDLE::PIECE_KIND::TRACK );
            BOOST_CHECK_EQUAL( pieces.front().m_layer, FRONT );
            BOOST_CHECK_EQUAL( pieces.back().m_layer, FRONT );
            BOOST_CHECK( pieces.front().m_line.CPoint( 0 ) == run.m_startPad );
            BOOST_CHECK( pieces.back().m_line.CLastPoint() == run.m_endPad );

            int vianum = 0;

            for( size_t i = 0; i < pieces.size(); i++ )
            {
                const BUNDLE::PIECE& piece = pieces[i];

                if( i % 2 == 1 )
                {
                    // A via joins the tracks either side of it, and they change layer there
                    BOOST_REQUIRE( piece.m_kind == BUNDLE::PIECE_KIND::VIA );
                    BOOST_CHECK( pieces[i - 1].m_line.CLastPoint() == piece.m_pos );
                    BOOST_CHECK( pieces[i + 1].m_line.CPoint( 0 ) == piece.m_pos );
                    BOOST_CHECK_NE( pieces[i - 1].m_layer, pieces[i + 1].m_layer );
                    vias.push_back( { run.m_net, piece.m_pos } );
                    vianum++;
                    continue;
                }

                BOOST_REQUIRE( piece.m_kind == BUNDLE::PIECE_KIND::TRACK );
                BOOST_REQUIRE( piece.m_layer == FRONT || piece.m_layer == BACK );
                BOOST_REQUIRE_GE( piece.m_line.PointCount(), 2 );

                const SHAPE_LINE_CHAIN& line = piece.m_line;

                for( int k = 0; k < line.SegmentCount(); k++ )
                {
                    SEG seg = line.CSegment( k );

                    BOOST_CHECK( seg.A != seg.B );

                    // The straight pieces to and from the pads are fanout's business.  A pad in
                    // line with its lane merges into the lane, and that segment is checked.
                    bool fromPad = i == 0 && k == 0 && seg.A == run.m_startPad
                                   && seg.B == run.m_bodyStart;
                    bool toPad = i + 1 == pieces.size() && k == line.SegmentCount() - 1
                                 && seg.B == run.m_endPad && seg.A == run.m_bodyEnd;

                    if( !fromPad && !toPad )
                        segs.push_back( { run.m_net, piece.m_layer, seg } );
                }

                // No collinear points left behind
                for( int k = 1; k + 1 < line.PointCount(); k++ )
                {
                    SEG chord( line.CPoint( k - 1 ), line.CPoint( k + 1 ) );
                    BOOST_CHECK_GT( chord.Distance( line.CPoint( k ) ), 0 );
                }
            }

            BOOST_CHECK_EQUAL( vianum, plan.Dives( run.m_net ) ? 2 : 0 );
        }
    }

    // Same layer, different nets: never closer than width plus clearance
    const int trackGap = aParams.m_trackWidth + aParams.m_clearance;
    int       minGap = std::numeric_limits<int>::max();
    int       violations = 0;

    for( size_t i = 0; i < segs.size(); i++ )
    {
        for( size_t j = i + 1; j < segs.size(); j++ )
        {
            if( segs[i].m_net == segs[j].m_net || segs[i].m_layer != segs[j].m_layer )
                continue;

            int d = segs[i].m_seg.Distance( segs[j].m_seg );
            minGap = std::min( minGap, d );

            if( d < trackGap && violations++ < 5 )
            {
                BOOST_ERROR( "nets " << segs[i].m_net << " and " << segs[j].m_net
                                     << " on layer " << segs[i].m_layer << " are " << d
                                     << " apart, need " << trackGap << ": " << segs[i].m_seg
                                     << " / " << segs[j].m_seg );
            }
        }
    }

    BOOST_TEST_MESSAGE( "closest same-layer approach " << minGap << ", need " << trackGap );
    BOOST_CHECK_EQUAL( violations, 0 );

    // Vias are on both layers: clear of every other net's track and via
    const int viaTrackGap = aParams.m_viaDiameter / 2 + aParams.m_trackWidth / 2
                            + aParams.m_clearance;
    const int viaViaGap = aParams.m_viaDiameter + aParams.m_clearance;
    int       viaViolations = 0;

    for( const LAID_VIA& via : vias )
    {
        for( const LAID_SEG& seg : segs )
        {
            if( seg.m_net != via.m_net && seg.m_seg.Distance( via.m_pos ) < viaTrackGap )
            {
                if( viaViolations++ < 5 )
                {
                    BOOST_ERROR( "via of net " << via.m_net << " at " << via.m_pos << " is "
                                               << seg.m_seg.Distance( via.m_pos )
                                               << " from net " << seg.m_net << ", need "
                                               << viaTrackGap );
                }
            }
        }

        for( const LAID_VIA& other : vias )
        {
            if( other.m_net != via.m_net
                && ( other.m_pos - via.m_pos ).EuclideanNorm() < viaViaGap )
            {
                if( viaViolations++ < 5 )
                    BOOST_ERROR( "vias of nets " << via.m_net << " and " << other.m_net
                                                 << " too close" );
            }
        }
    }

    BOOST_CHECK_EQUAL( viaViolations, 0 );
}


struct CASE
{
    std::vector<VECTOR2I> m_spine;
    std::vector<int>      m_start;
    std::vector<int>      m_target;
};


std::unique_ptr<BUNDLE> buildCase( const CASE& aCase, std::vector<BUNDLE::PAD_END>& aStarts,
                                   std::vector<BUNDLE::PAD_END>& aEnds )
{
    padsFor( aCase.m_spine, aCase.m_start, aCase.m_target, aStarts, aEnds );
    return std::make_unique<BUNDLE>( aStarts, aEnds, aCase.m_spine, params() );
}


std::vector<VECTOR2I> straightSpine()
{
    return { VECTOR2I( 0, 0 ), VECTOR2I( mm( 60 ), 0 ) };
}

} // namespace


BOOST_AUTO_TEST_SUITE( PnsBraidBundle )


BOOST_AUTO_TEST_CASE( IdentityStaysOnFront )
{
    CASE c{ straightSpine(), { 0, 1, 2, 3 }, { 0, 1, 2, 3 } };

    std::vector<BUNDLE::PAD_END> starts, ends;
    std::unique_ptr<BUNDLE>      bundle = buildCase( c, starts, ends );

    checkBundle( *bundle, starts, ends, params() );

    BOOST_CHECK_EQUAL( bundle->Plan()->StageCount(), 0 );
    BOOST_CHECK_EQUAL( bundle->ViaCount(), 0 );
    BOOST_CHECK( bundle->Windows().empty() );

    // No stage, so the lanes pack at track width plus clearance
    BOOST_CHECK_LT( bundle->Pitch(), params().m_viaDiameter + params().m_clearance );

    for( const BUNDLE::RUN& run : bundle->Runs() )
        BOOST_CHECK_EQUAL( run.m_pieces.size(), 1 );
}


BOOST_AUTO_TEST_CASE( SwapDivesOneNet )
{
    CASE c{ straightSpine(), { 0, 1, 2, 3 }, { 0, 2, 1, 3 } };

    std::vector<BUNDLE::PAD_END> starts, ends;
    std::unique_ptr<BUNDLE>      bundle = buildCase( c, starts, ends );

    checkBundle( *bundle, starts, ends, params() );

    BOOST_CHECK_EQUAL( bundle->Plan()->StageCount(), 1 );
    BOOST_CHECK_EQUAL( bundle->ViaCount(), 2 );
    BOOST_CHECK_EQUAL( bundle->Pitch(), params().m_viaDiameter + params().m_clearance + 10 );
}


BOOST_AUTO_TEST_CASE( FullReversal )
{
    CASE c{ straightSpine(), { 0, 1, 2, 3, 4, 5 }, { 5, 4, 3, 2, 1, 0 } };

    std::vector<BUNDLE::PAD_END> starts, ends;
    std::unique_ptr<BUNDLE>      bundle = buildCase( c, starts, ends );

    checkBundle( *bundle, starts, ends, params() );

    BOOST_CHECK_EQUAL( bundle->Plan()->StageCount(), 5 );
    BOOST_CHECK_EQUAL( bundle->ViaCount(), 10 );
    BOOST_CHECK_EQUAL( bundle->Windows().size(), 5 );

    // The windows go one after another, clear of the runways
    for( size_t k = 0; k < bundle->Windows().size(); k++ )
    {
        const BUNDLE::WINDOW& w = bundle->Windows()[k];
        BOOST_CHECK_GE( w.m_s0, bundle->Runway() );
        BOOST_CHECK_LE( w.m_s1, bundle->Length() - bundle->Runway() );

        if( k > 0 )
            BOOST_CHECK_GT( w.m_s0, bundle->Windows()[k - 1].m_s1 );
    }
}


BOOST_AUTO_TEST_CASE( MixedOrder )
{
    CASE c{ straightSpine(), { 0, 1, 2, 3, 4 }, { 2, 0, 4, 1, 3 } };

    std::vector<BUNDLE::PAD_END> starts, ends;
    std::unique_ptr<BUNDLE>      bundle = buildCase( c, starts, ends );

    checkBundle( *bundle, starts, ends, params() );
    BOOST_CHECK_GT( bundle->ViaCount(), 0 );
}


BOOST_AUTO_TEST_CASE( CornerIsRounded )
{
    // A right-angle corner, the reversal's stages on either side of it
    CASE c{ { VECTOR2I( 0, 0 ), VECTOR2I( mm( 30 ), 0 ), VECTOR2I( mm( 30 ), mm( 30 ) ) },
            { 0, 1, 2, 3 },
            { 3, 2, 1, 0 } };

    std::vector<BUNDLE::PAD_END> starts, ends;
    std::unique_ptr<BUNDLE>      bundle = buildCase( c, starts, ends );

    checkBundle( *bundle, starts, ends, params() );

    BOOST_CHECK_EQUAL( bundle->ViaCount(), 6 );
    BOOST_CHECK_GE( bundle->CornerRadius(), 1.5 * bundle->Pitch() + params().m_trackWidth / 2 );

    // The corner became an arc: more vertices, none of them the sharp corner
    BOOST_CHECK_GT( bundle->RoundedSpine().size(), 3 );

    for( const VECTOR2I& p : bundle->RoundedSpine() )
        BOOST_CHECK( p != VECTOR2I( mm( 30 ), 0 ) );
}


BOOST_AUTO_TEST_CASE( ZigzagSpine )
{
    // Two corners turning opposite ways, stages wherever the straights allow
    CASE c{ { VECTOR2I( 0, 0 ), VECTOR2I( mm( 25 ), 0 ), VECTOR2I( mm( 40 ), mm( 15 ) ),
              VECTOR2I( mm( 70 ), mm( 15 ) ) },
            { 0, 1, 2, 3, 4 },
            { 4, 2, 0, 3, 1 } };

    std::vector<BUNDLE::PAD_END> starts, ends;
    std::unique_ptr<BUNDLE>      bundle = buildCase( c, starts, ends );

    checkBundle( *bundle, starts, ends, params() );
}


BOOST_AUTO_TEST_CASE( ShortSpineSaysItDoesNotFit )
{
    CASE c{ { VECTOR2I( 0, 0 ), VECTOR2I( mm( 6 ), 0 ) }, { 0, 1, 2, 3 }, { 3, 2, 1, 0 } };

    std::vector<BUNDLE::PAD_END> starts, ends;
    std::unique_ptr<BUNDLE>      bundle = buildCase( c, starts, ends );

    BOOST_REQUIRE( bundle->IsValid() );
    BOOST_CHECK( !bundle->Fits() );

    // Still the plan's vias, still connected
    BOOST_CHECK_EQUAL( bundle->ViaCount(), bundle->Plan()->ViaCount() );
}


BOOST_AUTO_TEST_CASE( MismatchedNetsAreInvalid )
{
    std::vector<BUNDLE::PAD_END> starts = { { VECTOR2I( 0, 0 ), 0 }, { VECTOR2I( 0, mm( 1 ) ), 1 } };
    std::vector<BUNDLE::PAD_END> ends = { { VECTOR2I( mm( 20 ), 0 ), 0 },
                                          { VECTOR2I( mm( 20 ), mm( 1 ) ), 7 } };

    BUNDLE bundle( starts, ends, straightSpine(), params() );

    BOOST_CHECK( !bundle.IsValid() );
    BOOST_CHECK( bundle.Runs().empty() );

    BUNDLE noSpine( starts, starts, { VECTOR2I( 0, 0 ) }, params() );
    BOOST_CHECK( !noSpine.IsValid() );
}


/**
 * The placer end to end: four pads of MCIO1 selected, a spine towards IN1, one commit.
 */
namespace
{

struct BUNDLE_IFACE : public PNS_KICAD_IFACE_BASE
{
    void AddItem( PNS::ITEM* aItem ) override
    {
        if( aItem->Kind() == PNS::ITEM::SEGMENT_T )
            m_segLayers.insert( aItem->Layer() );
        else if( aItem->Kind() == PNS::ITEM::VIA_T )
            m_vias++;

        m_nets.insert( aItem->Net() );
        m_added++;
    }

    void Commit() override { m_commits++; }

    std::set<int>             m_segLayers;
    std::set<PNS::NET_HANDLE> m_nets;
    int                       m_vias = 0;
    int                       m_added = 0;
    int                       m_commits = 0;
};


struct BRAID_BUNDLE_FIXTURE
{
    BRAID_BUNDLE_FIXTURE() : m_routingSettings( nullptr, "" ) {}

    SETTINGS_MANAGER       m_settingsManager;
    std::unique_ptr<BOARD> m_board;
    PNS::ROUTER            m_router;
    BUNDLE_IFACE           m_iface;
    PNS::ROUTING_SETTINGS  m_routingSettings;
};


VECTOR2I at( double aX, double aY )
{
    return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
}

} // namespace


BOOST_FIXTURE_TEST_CASE( PlacerCommitsWholeBundleOnce, BRAID_BUNDLE_FIXTURE )
{
    KI_TEST::LoadBoard( m_settingsManager, "issue24772/fw16_MCIO8i", m_board );
    BOOST_REQUIRE( m_board );

    FOOTPRINT* mcio = m_board->FindFootprintByReference( wxT( "MCIO1" ) );
    FOOTPRINT* in = m_board->FindFootprintByReference( wxT( "IN1" ) );
    BOOST_REQUIRE( mcio && in );

    m_iface.SetBoard( m_board.get() );
    m_router.SetInterface( &m_iface );
    m_router.ClearWorld();
    m_router.SyncWorld();
    m_router.LoadSettings( &m_routingSettings );
    m_router.SetMode( PNS::PNS_MODE_ROUTE_BRAID );
    m_router.Settings().SetAllowDRCViolations( true );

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

    const int      front = m_iface.GetPNSLayerFromBoardLayer( F_Cu );
    const int      back = m_iface.GetPNSLayerFromBoardLayer( B_Cu );
    const VECTOR2I start = at( 58, 32 );

    PNS::SIZES_SETTINGS sizes( m_router.Sizes() );
    m_iface.SetStartLayerFromPCBNew( F_Cu );
    BOOST_REQUIRE( m_iface.ImportSizes( sizes, items[0], nullptr, pads[0]->GetPosition() ) );
    m_router.UpdateSizes( sizes );

    BOOST_REQUIRE_MESSAGE( m_router.StartRouting( start, nullptr, front ),
                           m_router.FailureReason() );

    PNS::BRAID_PLACER* placer = dynamic_cast<PNS::BRAID_PLACER*>( m_router.Placer() );
    BOOST_REQUIRE( placer );

    placer->SetBundlePads( items );
    BOOST_REQUIRE( placer->IsBundle() );

    // Down from MCIO1, a bend, and down onto IN1: the end order is the start order reversed
    const std::vector<VECTOR2I> spine = { at( 58, 60 ), at( 88.4, 85 ), at( 88.4, 98 ) };

    for( const VECTOR2I& p : spine )
    {
        BOOST_REQUIRE( m_router.Move( p, nullptr ) );
        BOOST_CHECK( !m_router.FixRoute( p, nullptr, false, false ) );
    }

    BOOST_CHECK_EQUAL( m_iface.m_commits, 0 );

    // The preview is the whole bundle
    BOOST_REQUIRE( m_router.Move( at( 88.4, 99 ), nullptr ) );

    const PNS::BRAID_BUNDLE* bundle = placer->Bundle();
    BOOST_REQUIRE( bundle );
    BOOST_CHECK( bundle->Fits() );
    BOOST_CHECK_EQUAL( bundle->Runs().size(), 4 );
    BOOST_CHECK_GT( bundle->ViaCount(), 0 );
    BOOST_CHECK_GT( placer->Traces().Size(), 4 );

    // A double-click finishes on the last fixed vertex and commits once
    BOOST_CHECK( m_router.FixRoute( spine.back(), nullptr, true, false ) );

    bundle = placer->Bundle();
    BOOST_REQUIRE( bundle );

    const int expectedVias = bundle->ViaCount();

    // Each net runs to its pad on IN1
    for( const PNS::BRAID_BUNDLE::RUN& run : bundle->Runs() )
    {
        bool onIn = false;

        // Bundle nets are numbered in the order the pads were handed over
        BOOST_REQUIRE( run.m_net >= 0 && run.m_net < (int) pads.size() );

        for( PAD* pad : in->Pads() )
        {
            if( pad->GetPosition() == run.m_endPad
                && pad->GetNetCode() == pads[run.m_net]->GetNetCode() )
            {
                onIn = true;
            }
        }

        BOOST_CHECK_MESSAGE( onIn, "run " << run.m_net << " does not end on IN1" );
    }

    m_router.StopRouting();

    BOOST_CHECK_EQUAL( m_iface.m_commits, 1 );
    BOOST_CHECK_EQUAL( m_iface.m_vias, expectedVias );
    BOOST_CHECK( m_iface.m_segLayers.count( front ) );
    BOOST_CHECK( m_iface.m_segLayers.count( back ) );

    std::set<PNS::NET_HANDLE> wanted;

    for( PNS::ITEM* item : items )
        wanted.insert( item->Net() );

    BOOST_CHECK( m_iface.m_nets == wanted );
}


BOOST_AUTO_TEST_SUITE_END()
