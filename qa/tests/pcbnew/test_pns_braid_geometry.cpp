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
#include <pcb_track.h>
#include <pcbnew_utils/board_test_utils.h>
#include <settings/settings_manager.h>

#include <router/pns_braid_arcs.h>
#include <router/pns_braid_placer.h>
#include <router/pns_kicad_iface.h>
#include <router/pns_router.h>
#include <router/pns_routing_settings.h>
#include <router/pns_sizes_settings.h>

#include "braid_qa_shapes.h"
#include "braid_qa_svg.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <sstream>
#include <vector>

#include <unistd.h>


/**
 * The braid bundle's spine geometry under any spine the user can drag to, on braid-router's
 * test board (qa/data/pcbnew/braid_test), through the real placer.
 *
 *   Stress     a QA port of the prototype's stress.ts: per band, a few hundred seeded spines of
 *              2 to 6 vertices (random, doubling back, near-coincident vertices, sharp zigzags,
 *              vertices on and beside the holes, spines along the holes), every one built and
 *              checked: same-layer pieces of different nets never closer than track width
 *              plus clearance (vias too), fans included; no body piece through board copper
 *              (a bundle pad included) unless the bundle reports a problem there and refuses to
 *              commit; no fan piece through copper at all.  Rates are printed, the nets the
 *              fans left out among them; violations must be zero.  With BRAID_QA_SVG_DIR set,
 *              pictures of the worst (and of the spines BRAID_QA_STRESS_PICTURES names).  The
 *              fans are curved; BRAID_QA_FAN_STYLE=staircase runs it with the staircase.
 *   Locality   a vertex far from a hole moved in steps: the pieces near the hole never change.
 *   Continuity a vertex swept across a hole and back: the side the bundle passes it on flips
 *              at most once per pass.
 *   The user's two faults, by name: lanes folded by close vertices, and a far edit that made
 *   the bundle rethink its way past a hole.
 */
namespace
{

struct GEO_IFACE : public PNS_KICAD_IFACE_BASE
{
    void AddItem( PNS::ITEM* aItem ) override { m_added++; }
    void Commit() override { m_commits++; }

    int m_added = 0;
    int m_commits = 0;
};


VECTOR2I at( double aX, double aY )
{
    return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
}


std::string caseName()
{
    return "PnsBraidGeometry_" + boost::unit_test::framework::current_test_case().p_name.get();
}


/// What one bundle breaks or reports.
struct VERDICT
{
    int         m_selfViolations = 0;   ///< Same-layer body pieces (or vias) too close.
    int         m_unflagged = 0;        ///< Body pieces through board copper, no problem there.
    int         m_boardHits = 0;        ///< Body pieces through board copper.
    int         m_padHits = 0;          ///< Of those, on another bundle net's own pad.
    int         m_fanHits = 0;          ///< Fan pieces through copper: a fan draws only what
                                        ///< came clean, so any is a violation.
    int         m_leftOut = 0;          ///< Net ends the fans left out (not drawn).
    bool        m_refused = false;      ///< CommitRefusal() says no.
    bool        m_problems = false;
    bool        m_stale = false;
    int         m_minGap = std::numeric_limits<int>::max();
    std::string m_why;

    bool Violates() const
    {
        return m_selfViolations > 0 || m_unflagged > 0 || m_fanHits > 0
               || ( m_boardHits > 0 && !m_refused );
    }

    bool Clean() const
    {
        return !Violates() && !m_problems && m_boardHits == 0 && !m_stale && m_leftOut == 0;
    }
};


struct GEOMETRY_FIXTURE
{
    GEOMETRY_FIXTURE() : m_routingSettings( nullptr, "" ) {}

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
     * Draw band aFrom -> aTo straight, from 3 mm past aFrom's column to 3 mm short of aTo's,
     * and finish drawing: the placer is left editing, so SetSpine() can try any spine.
     */
    PNS::BRAID_PLACER* begin( const wxString& aFrom, const wxString& aTo )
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

        m_spineStart = VECTOR2I( from->GetPosition().x + pcbIUScale.mmToIU( 3 ),
                                 column.Centre().y );
        m_spineEnd = VECTOR2I( to->GetPosition().x - pcbIUScale.mmToIU( 3 ), column.Centre().y );

        BOOST_REQUIRE_MESSAGE( m_router.StartRouting( m_spineStart, nullptr, m_front ),
                               m_router.FailureReason() );

        PNS::BRAID_PLACER* placer = dynamic_cast<PNS::BRAID_PLACER*>( m_router.Placer() );
        BOOST_REQUIRE( placer );

        // Blind and buried vias as the layer pair asks, though the test boards have none
        placer->SetThroughViasOnly( false );
        placer->SetBundlePads( items );
        BOOST_REQUIRE( placer->IsBundle() );

        BOOST_REQUIRE( m_router.Move( m_spineEnd, nullptr ) );
        BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, false, false ) );
        BOOST_CHECK( !m_router.FixRoute( m_spineEnd, nullptr, true, false ) );
        BOOST_REQUIRE( placer->IsEditing() );

        // BRAID_QA_ARCS=0: the copper as chords (BRAID_FAN_PARAMS::m_arcs off), to compare
        if( const char* arcs = std::getenv( "BRAID_QA_ARCS" ) )
            placer->SetArcs( std::atoi( arcs ) != 0 );

        return placer;
    }

    /// Holes and through vias on the board (what the bundle cannot pass on either layer).
    std::vector<VECTOR2I> throughCopper() const
    {
        std::vector<VECTOR2I> out;

        for( FOOTPRINT* fp : m_board->Footprints() )
        {
            for( PAD* pad : fp->Pads() )
            {
                if( pad->GetAttribute() == PAD_ATTRIB::NPTH )
                    out.push_back( pad->GetPosition() );
            }
        }

        for( PCB_TRACK* track : m_board->Tracks() )
        {
            if( track->Type() == PCB_VIA_T )
                out.push_back( track->GetPosition() );
        }

        return out;
    }

    /// Nanometres two tracks may come short of the spacing by the grid alone (judge()).
    static constexpr int ARC_GRID_SLACK = 20;

    int spacing()
    {
        const PNS::SIZES_SETTINGS& sizes = m_router.Sizes();
        return sizes.TrackWidth() + std::max( sizes.Clearance(), sizes.MinClearance() );
    }

    /// Every invariant of the stress test, on the bundle on show.
    VERDICT judge( PNS::BRAID_PLACER* aPlacer )
    {
        VERDICT                  v;
        const PNS::BRAID_BUNDLE* bundle = aPlacer->Bundle();

        if( !bundle )
        {
            v.m_stale = true;
            return v;
        }

        v.m_stale = aPlacer->IsBundleStale();
        v.m_problems = !bundle->Problems().empty();

        const PNS::SIZES_SETTINGS& sizes = m_router.Sizes();
        const int                  clearance = std::max( sizes.Clearance(), sizes.MinClearance() );
        const int                  trackGap = sizes.TrackWidth() + clearance;
        const int viaTrackGap = sizes.ViaDiameter() / 2 + sizes.TrackWidth() / 2 + clearance;
        const int viaViaGap = sizes.ViaDiameter() + clearance;

        struct LAID
        {
            int              m_net;
            int              m_layer;
            SEG              m_seg;      ///< An arc's chord.
            BRAID_QA::STROKE m_stroke;   ///< The copper: the segment, or the arc.
            bool             m_fan = false;
            bool             m_chords = false;   ///< Left as its chords (no arcs).
        };

        std::vector<LAID>                    segs;
        std::vector<std::pair<int, VECTOR2I>> vias;

        for( const PNS::BRAID_BUNDLE::RUN& run : bundle->Runs() )
        {
            for( size_t i = 0; i < run.m_pieces.size(); i++ )
            {
                const PNS::BRAID_BUNDLE::PIECE& piece = run.m_pieces[i];

                if( piece.m_kind == PNS::BRAID_BUNDLE::PIECE_KIND::VIA )
                {
                    vias.emplace_back( run.m_net, piece.m_pos );
                    continue;
                }

                // Every segment and arc, the fans' too (milestone 8)
                for( const BRAID_QA::STROKE& stroke : BRAID_QA::Strokes( piece.m_line ) )
                {
                    segs.push_back( { run.m_net, piece.m_layer, stroke.m_seg, stroke, piece.m_fan,
                                      piece.m_line.ArcCount() == 0 } );
                }
            }
        }

        std::ostringstream why;

        for( size_t i = 0; i < segs.size(); i++ )
        {
            for( size_t j = i + 1; j < segs.size(); j++ )
            {
                if( segs[i].m_net == segs[j].m_net || segs[i].m_layer != segs[j].m_layer )
                    continue;

                const int d = KiROUND( BRAID_QA::Distance( segs[i].m_stroke, segs[j].m_stroke ) );
                v.m_minGap = std::min( v.m_minGap, d );

                // (hero finding 4) Short by less than ARC_GRID_SLACK is the grid: lanes moving over
                // a corner are fitted as arcs through points rounded to the nanometre, and two
                // such neighbours' roundings need not agree (KiCad's own DRC lets 500 nm by)
                if( d < trackGap - ARC_GRID_SLACK )
                {
                    if( v.m_selfViolations++ == 0 )
                    {
                        auto words =
                                []( const LAID& aL )
                                {
                                    std::ostringstream w;
                                    w << ( aL.m_fan ? "fan " : "body " )
                                      << ( aL.m_chords ? "(no arcs) " : "" )
                                      << ( aL.m_stroke.m_isArc ? "arc " : "segment " )
                                      << aL.m_seg.A << " " << aL.m_seg.B;

                                    if( aL.m_stroke.m_isArc )
                                        w << " r " << aL.m_stroke.m_arc.GetRadius();

                                    return w.str();
                                };

                        why << "nets " << segs[i].m_net << "/" << segs[j].m_net << " " << d
                            << " apart at " << segs[i].m_seg.A << " (" << words( segs[i] )
                            << " / " << words( segs[j] ) << "); ";
                    }
                }
            }
        }

        for( const auto& [net, pos] : vias )
        {
            for( const LAID& seg : segs )
            {
                if( seg.m_net != net && BRAID_QA::Distance( seg.m_stroke, pos ) < viaTrackGap )
                {
                    if( v.m_selfViolations++ == 0 )
                        why << "via of net " << net << " at " << pos << " on net " << seg.m_net
                            << "; ";
                }
            }

            for( const auto& [other, opos] : vias )
            {
                if( other != net && ( opos - pos ).EuclideanNorm() < viaViaGap )
                    v.m_selfViolations++;
            }
        }

        v.m_leftOut = (int) bundle->FanGaps().size();

        // Board copper: only where the bundle says there is a problem, and never committed.
        // A fan piece never: the fans draw only what came clean.
        const double width = 2.0 * bundle->HalfWidth() + bundle->Pitch();

        for( const PNS::BRAID_PLACER::COLLISION& c : aPlacer->CollisionList() )
        {
            if( c.m_fan )
            {
                if( v.m_fanHits++ == 0 )
                {
                    why << "fan " << ( c.m_kind == PNS::ITEM::VIA_T ? "via" : "segment" ) << " "
                        << c.m_seg << " layer " << c.m_layer << " hits kind "
                        << (int) c.m_obstacleKind << "; ";
                }

                continue;
            }

            if( !c.m_body )
                continue;

            // A bundle piece has no board item behind it; nor has a board hole (an NPTH pad's
            // hole), which carries no bundle net
            const std::vector<PNS::NET_HANDLE> nets = aPlacer->CurrentNets();
            const bool bundleNet = std::find( nets.begin(), nets.end(), c.m_obstacleNet )
                                   != nets.end();

            if( !c.m_obstacleParent && bundleNet )
            {
                if( v.m_selfViolations++ == 0 )
                    why << "body " << ( c.m_kind == PNS::ITEM::VIA_T ? "via" : "segment" )
                        << " " << c.m_seg << " layer " << c.m_layer << " hits body "
                        << ( c.m_obstacleKind == PNS::ITEM::VIA_T ? "via" : "segment" ) << "; ";

                continue;
            }

            v.m_boardHits++;

            // The body over a bundle net's own pad: it stops short of them since milestone 8
            if( c.m_obstacleParent && c.m_obstacleParent->Type() == PCB_PAD_T && bundleNet )
                v.m_padHits++;

            // Where along the bundle the piece lies (a long lane segment spans a stretch)
            const double sa = bundle->ArclengthAt( c.m_seg.A );
            const double sb = bundle->ArclengthAt( c.m_seg.B );
            const double s = ( sa + sb ) / 2.0;
            bool         flagged = false;

            for( const PNS::BRAID_BUNDLE::PROBLEM& p : bundle->Problems() )
            {
                if( p.m_kind != PNS::BRAID_BUNDLE::PROBLEM_KIND::CORNER
                    && std::max( sa, sb ) >= p.m_s0 - width
                    && std::min( sa, sb ) <= p.m_s1 + width )
                {
                    flagged = true;
                }
            }

            if( !flagged && v.m_unflagged++ == 0 )
                why << "unflagged " << ( c.m_kind == PNS::ITEM::VIA_T ? "via" : "segment" )
                    << " " << c.m_seg << " layer " << c.m_layer << " hits kind "
                    << (int) c.m_obstacleKind << " (s " << s << "); ";
        }

        v.m_refused = !aPlacer->CommitRefusal().IsEmpty();

        if( v.m_boardHits > 0 && !v.m_refused )
            why << "board hit but committable; ";

        v.m_why = why.str();
        return v;
    }

    void picture( PNS::BRAID_PLACER* aPlacer, const std::string& aName,
                  const std::vector<VECTOR2I>& aDrawn, const std::string& aCaption = "" )
    {
        if( !BRAID_QA::SVG::Enabled() || !aPlacer->Bundle() )
            return;

        const PNS::BRAID_BUNDLE* bundle = aPlacer->Bundle();
        BRAID_QA::SVG            svg( aName );
        BOX2I                    area( bundle->RoundedSpine().front() );

        for( const VECTOR2I& p : aDrawn )
            area.Merge( p );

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

        // The spine as the user drew it, its vertices as small squares
        svg.Polyline( aDrawn, pcbIUScale.mmToIU( 0.05 ), "#7f7f7f", 0.7 );

        for( const VECTOR2I& p : aDrawn )
            svg.Circle( p, pcbIUScale.mmToIU( 0.5 ), "none", 1.0, "#7f7f7f",
                        pcbIUScale.mmToIU( 0.06 ) );

        const PNS::SIZES_SETTINGS&       sizes = m_router.Sizes();
        const PNS::BRAID_PLACER::LAYERS& layers = aPlacer->BundleLayers();

        BRAID_QA::DrawBundle( svg, *bundle, layers.m_front, layers.m_other, sizes.TrackWidth(),
                              sizes.ViaDiameter(), sizes.ViaDrill(), 0,
                              m_iface.GetBoardLayerFromPNSLayer( layers.m_front ),
                              m_iface.GetBoardLayerFromPNSLayer( layers.m_other ),
                              aPlacer->LayerPairText().ToStdString() );

        for( const PNS::BRAID_PLACER::COLLISION& c : aPlacer->CollisionList() )
        {
            if( c.m_body )
            {
                svg.Circle( ( c.m_seg.A + c.m_seg.B ) / 2, pcbIUScale.mmToIU( 0.6 ), "none", 1.0,
                            c.m_obstacleParent ? "#ff00ff" : "#000000",
                            pcbIUScale.mmToIU( 0.06 ) );
            }
        }

        if( !aCaption.empty() )
            svg.Caption( aCaption );

        for( const auto& [label, text] : aPlacer->Status() )
            svg.Caption( "status " + label.ToStdString() + ": " + text.ToStdString() );

        BOOST_CHECK( svg.Write() );
    }

    /// The pieces within aRadius of aCentre: segments and vias, per net and layer, sorted.
    std::vector<std::tuple<int, int, VECTOR2I, VECTOR2I>> near( const PNS::BRAID_BUNDLE& aBundle,
                                                                const VECTOR2I& aCentre,
                                                                int aRadius ) const
    {
        std::vector<std::tuple<int, int, VECTOR2I, VECTOR2I>> out;

        for( const PNS::BRAID_BUNDLE::RUN& run : aBundle.Runs() )
        {
            for( const PNS::BRAID_BUNDLE::PIECE& piece : run.m_pieces )
            {
                if( piece.m_kind == PNS::BRAID_BUNDLE::PIECE_KIND::VIA )
                {
                    if( ( piece.m_pos - aCentre ).EuclideanNorm() < aRadius )
                        out.emplace_back( run.m_net, -1, piece.m_pos, piece.m_pos );

                    continue;
                }

                for( int k = 0; k < piece.m_line.SegmentCount(); k++ )
                {
                    const SEG seg = piece.m_line.CSegment( k );

                    if( seg.Distance( aCentre ) >= aRadius )
                        continue;

                    // The part inside the disc, to a tenth of a micron: a segment that only
                    // got longer or shorter outside it is the same copper near the centre
                    const VECTOR2D a( seg.A );
                    const VECTOR2D d = VECTOR2D( seg.B ) - a;
                    const VECTOR2D c( aCentre );
                    const double   len2 = d.Dot( d );
                    double         t0 = 0.0;
                    double         t1 = 1.0;

                    if( len2 > 0.0 )
                    {
                        const double mid = ( c - a ).Dot( d ) / len2;
                        const double off2 = ( a + d * mid - c ).Dot( a + d * mid - c );
                        const double half = std::sqrt( std::max( 0.0, ( (double) aRadius * aRadius
                                                                        - off2 ) / len2 ) );
                        t0 = std::max( 0.0, mid - half );
                        t1 = std::min( 1.0, mid + half );
                    }

                    auto round100 =
                            []( const VECTOR2D& aP )
                            {
                                return VECTOR2I( KiROUND( aP.x / 100.0 ) * 100,
                                                 KiROUND( aP.y / 100.0 ) * 100 );
                            };

                    out.emplace_back( run.m_net, piece.m_layer, round100( a + d * t0 ),
                                      round100( a + d * t1 ) );
                }
            }
        }

        std::sort( out.begin(), out.end(),
                   []( const auto& aA, const auto& aB )
                   {
                       const auto& [n0, l0, a0, b0] = aA;
                       const auto& [n1, l1, a1, b1] = aB;
                       return std::tie( n0, l0, a0.x, a0.y, b0.x, b0.y )
                              < std::tie( n1, l1, a1.x, a1.y, b1.x, b1.y );
                   } );

        return out;
    }

    /**
     * The same pieces near a point, to a few tenths of a micron: a lane's segment through it
     * that starts somewhere else (where a stage's spread closes, far off) is the same copper
     * there, its ends rounded to the grid elsewhere tilting it by a hair.
     */
    static bool sameNear( const std::vector<std::tuple<int, int, VECTOR2I, VECTOR2I>>& aA,
                          const std::vector<std::tuple<int, int, VECTOR2I, VECTOR2I>>& aB )
    {
        if( aA.size() != aB.size() )
            return false;

        for( size_t i = 0; i < aA.size(); i++ )
        {
            const auto& [n0, l0, a0, b0] = aA[i];
            const auto& [n1, l1, a1, b1] = aB[i];

            if( n0 != n1 || l0 != l1 || ( a0 - a1 ).EuclideanNorm() > 300
                || ( b0 - b1 ).EuclideanNorm() > 300 )
            {
                return false;
            }
        }

        return true;
    }

    /**
     * Is a stage's spread within aRadius of aP along aBundle's spine?  Where a stage stands
     * depends on the whole spine, so its spread may come and go near a hole with a far edit;
     * what the bundle does at the hole itself (its spine there) may not.
     */
    static bool spreadNear( const PNS::BRAID_BUNDLE& aBundle, const VECTOR2I& aP, int aRadius )
    {
        const double s = aBundle.ArclengthAt( aP );

        for( const PNS::BRAID_BUNDLE::SPREAD& z : aBundle.Spreads() )
        {
            if( s > z.m_in - aRadius && s < z.m_out + aRadius )
                return true;
        }

        return false;
    }

    /// The stages whose windows end before the spine passes aP: which lanes the nets ride there.
    static int stagesBefore( const PNS::BRAID_BUNDLE& aBundle, const VECTOR2I& aP )
    {
        const double s = aBundle.ArclengthAt( aP );
        int          count = 0;

        for( const PNS::BRAID_BUNDLE::WINDOW& w : aBundle.Windows() )
            count += w.m_s1 < s;

        return count;
    }

    /// The same points to a micron: a detour rebuilt from a spine measured afresh may sit a
    /// fraction of a micron off where it sat.
    static bool sameSpine( const std::vector<VECTOR2I>& aA, const std::vector<VECTOR2I>& aB )
    {
        if( aA.size() != aB.size() )
            return false;

        for( size_t i = 0; i < aA.size(); i++ )
        {
            if( ( aA[i] - aB[i] ).EuclideanNorm() > 1000 )
                return false;
        }

        return true;
    }

    /// The rounded spine's points within aRadius of aP.
    static std::vector<VECTOR2I> spineNear( const PNS::BRAID_BUNDLE& aBundle, const VECTOR2I& aP,
                                            int aRadius )
    {
        std::vector<VECTOR2I> out;

        for( const VECTOR2I& p : aBundle.RoundedSpine() )
        {
            if( ( p - aP ).EuclideanNorm() < aRadius )
                out.push_back( p );
        }

        return out;
    }

    /**
     * With BRAID_QA_DIGEST_LOG naming a file, one line per call: aLabel and the digest of the
     * bundle on show (BRAID_QA::Digest()).  Two runs' logs differ where a build was not a pure
     * function of its inputs.
     */
    static void logDigest( PNS::BRAID_PLACER* aPlacer, const std::string& aLabel )
    {
        static std::ofstream* log = nullptr;
        static bool           asked = false;

        if( !asked )
        {
            asked = true;

            if( const char* path = std::getenv( "BRAID_QA_DIGEST_LOG" ) )
                log = new std::ofstream( path, std::ios::app );
        }

        if( !log )
            return;

        *log << aLabel << " "
             << ( aPlacer->Bundle() ? BRAID_QA::DigestText( *aPlacer->Bundle() ) : "none" )
             << "\n";

        // BRAID_QA_DUMP_AT=label: the whole bundle at that line too
        if( const char* at = std::getenv( "BRAID_QA_DUMP_AT" ) )
        {
            if( aLabel == at && aPlacer->Bundle() )
                *log << BRAID_QA::DumpText( *aPlacer->Bundle() );
        }
        log->flush();
    }

    SETTINGS_MANAGER       m_settingsManager;
    std::unique_ptr<BOARD> m_board;
    PNS::ROUTER            m_router;
    GEO_IFACE              m_iface;
    PNS::ROUTING_SETTINGS  m_routingSettings;
    int                    m_front = 0;
    int                    m_back = 0;
    VECTOR2I               m_spineStart;
    VECTOR2I               m_spineEnd;

    /// The routing layer pair begin() sets, as the tool does from the frame's; none by default.
    std::optional<std::pair<PCB_LAYER_ID, PCB_LAYER_ID>> m_pair;
};


/// A tiny seeded generator, the same numbers on every platform.
struct RNG
{
    explicit RNG( uint32_t aSeed ) : m_gen( aSeed ) {}

    double Uniform( double aLo, double aHi )
    {
        return aLo + ( aHi - aLo ) * ( m_gen() / 4294967296.0 );
    }

    int Int( int aLo, int aHi ) { return std::min( aHi, (int) Uniform( aLo, aHi + 1 ) ); }

    std::mt19937 m_gen;
};


const char* KIND_NAMES[] = { "random", "doubling back", "near-coincident", "sharp zigzag",
                             "on and beside holes", "along the holes" };


/**
 * Spine number aIndex of a band from aStart to aEnd (IU), with the board's through copper
 * aHoles, of kind aIndex % 6 (KIND_NAMES).
 */
std::vector<VECTOR2I> stressSpine( RNG& aRng, int aIndex, const VECTOR2I& aStart,
                                   const VECTOR2I& aEnd, const std::vector<VECTOR2I>& aHoles )
{
    const double x0 = aStart.x / 1e6 + 2.0;
    const double x1 = aEnd.x / 1e6 - 2.0;
    const double yc = aStart.y / 1e6;
    const int    kind = aIndex % 6;
    const int    inner = aRng.Int( 0, 4 );

    std::vector<VECTOR2D> pts;

    auto randomPoint =
            [&]()
            {
                return VECTOR2D( aRng.Uniform( x0, x1 ), aRng.Uniform( yc - 14.0, yc + 14.0 ) );
            };

    std::vector<VECTOR2D> holes;

    for( const VECTOR2I& h : aHoles )
    {
        const VECTOR2D p( h.x / 1e6, h.y / 1e6 );

        if( p.x > x0 - 5.0 && p.x < x1 + 5.0 && std::abs( p.y - yc ) < 20.0 )
            holes.push_back( p );
    }

    std::sort( holes.begin(), holes.end(),
               []( const VECTOR2D& aA, const VECTOR2D& aB ) { return aA.x < aB.x; } );

    switch( kind )
    {
    case 0:
    case 1:
        for( int k = 0; k < inner; k++ )
            pts.push_back( randomPoint() );

        if( kind == 0 )
        {
            std::sort( pts.begin(), pts.end(),
                       []( const VECTOR2D& aA, const VECTOR2D& aB ) { return aA.x < aB.x; } );
        }

        break;

    case 2:
    {
        for( int k = 0; k < std::max( 1, inner - 1 ); k++ )
            pts.push_back( randomPoint() );

        std::sort( pts.begin(), pts.end(),
                   []( const VECTOR2D& aA, const VECTOR2D& aB ) { return aA.x < aB.x; } );

        // A twin of a vertex, a hair to a millimetre and a half away, either side of it
        const int    k = aRng.Int( 0, (int) pts.size() - 1 );
        const double r = aRng.Uniform( 0.0, 1.0 ) < 0.5 ? aRng.Uniform( 0.01, 0.1 )
                                                         : aRng.Uniform( 0.1, 1.5 );
        const double a = aRng.Uniform( 0.0, 2.0 * M_PI );

        pts.insert( pts.begin() + k + ( aRng.Uniform( 0, 1 ) < 0.5 ? 1 : 0 ),
                    pts[k] + VECTOR2D( r * std::cos( a ), r * std::sin( a ) ) );
        break;
    }

    case 3:
    {
        double x = aRng.Uniform( x0, ( x0 + x1 ) / 2.0 );
        double s = aRng.Uniform( 0, 1 ) < 0.5 ? 1.0 : -1.0;

        for( int k = 0; k < std::max( 2, inner ); k++ )
        {
            pts.emplace_back( x, yc + s * aRng.Uniform( 1.0, 8.0 ) );
            x += aRng.Uniform( 1.0, 5.0 );
            s = -s;
        }

        break;
    }

    case 4:
        for( int k = 0; k < std::max( 1, inner ) && !holes.empty(); k++ )
        {
            const VECTOR2D h = holes[aRng.Int( 0, (int) holes.size() - 1 )];
            const double   r = aRng.Uniform( 0, 1 ) < 0.3 ? 0.0 : aRng.Uniform( 0.0, 6.0 );
            const double   a = aRng.Uniform( 0.0, 2.0 * M_PI );

            pts.push_back( h + VECTOR2D( r * std::cos( a ), r * std::sin( a ) ) );
        }

        std::sort( pts.begin(), pts.end(),
                   []( const VECTOR2D& aA, const VECTOR2D& aB ) { return aA.x < aB.x; } );
        break;

    case 5:
        for( const VECTOR2D& h : holes )
        {
            if( pts.size() >= 4 )
                break;

            pts.push_back( h + VECTOR2D( aRng.Uniform( -2.0, 2.0 ), aRng.Uniform( -2.0, 2.0 ) ) );
        }

        break;
    }

    std::vector<VECTOR2I> spine = { aStart };

    for( const VECTOR2D& p : pts )
        spine.push_back( at( p.x, p.y ) );

    spine.push_back( aEnd );
    return spine;
}


std::string spineText( const std::vector<VECTOR2I>& aSpine )
{
    std::ostringstream out;

    for( const VECTOR2I& p : aSpine )
        out << "(" << p.x / 1e6 << ", " << p.y / 1e6 << ") ";

    return out.str();
}

/**
 * The fans' style for aPlacer: curved (the default), or the staircase with BRAID_QA_FAN_STYLE
 * set to "staircase", for comparing the two.  Returns its name.
 */
std::string fanStyleAsked( PNS::BRAID_PLACER* aPlacer )
{
    const char*           asked = std::getenv( "BRAID_QA_FAN_STYLE" );
    PNS::BRAID_FAN_PARAMS fan;
    std::string           name = "curved";

    if( asked && std::string( asked ) == "staircase" )
    {
        fan.m_style = PNS::BRAID_FAN_PARAMS::STYLE::STAIRCASE;
        name = "staircase";
    }

    // BRAID_QA_CHORD_ERROR=IU: curves drawn to another chord error (a huge one: by the arc step
    // alone, as before the chord error)
    if( const char* error = std::getenv( "BRAID_QA_CHORD_ERROR" ) )
    {
        fan.m_chordError = std::atoi( error );
        name += ", chord error " + std::string( error );
    }

    // BRAID_QA_ARCS=0: the copper as chords (BRAID_FAN_PARAMS::m_arcs off), to compare
    if( const char* arcs = std::getenv( "BRAID_QA_ARCS" ) )
    {
        fan.m_arcs = std::atoi( arcs ) != 0;
        name += fan.m_arcs ? ", arcs" : ", chords";
    }

    aPlacer->SetFanParams( fan );
    return name;
}


/**
 * The stress test on board aBoard (under qa/data/pcbnew), the fixture's layer pair as set.  Per
 * band, SPINES seeded spines through the real placer; every one judged.  Prints the rates per
 * band and per kind (tagged aTag); any violation fails.
 */
/// A band of a test board for the stress test: its name, and the parts it runs between.
struct STRESS_BAND
{
    const char* m_name;
    const char* m_from;
    const char* m_to;
};


void stress( GEOMETRY_FIXTURE& aF, const wxString& aBoard, const std::string& aTag,
             const std::vector<STRESS_BAND>& aBands = { { "A", "J1", "J2" }, { "B", "J3", "J4" },
                                                        { "C", "J5", "J6" } },
             int aSpines = 240 )
{
    using CLOCK = std::chrono::steady_clock;

    const int SPINES = aSpines;
    int       exitsSeen = 0;

    for( const STRESS_BAND& band : aBands )
    {
        aF.setUp( aBoard );

        PNS::BRAID_PLACER*          placer = aF.begin( band.m_from, band.m_to );
        const std::vector<VECTOR2I> holes = aF.throughCopper();
        RNG                         rng( 20261109u + band.m_name[0] );
        const std::string           style = fanStyleAsked( placer );

        int    clean = 0;
        int    padHits = 0;
        int    leftOutSpines = 0;
        int    leftOutNets = 0;
        int    netEnds = 0;
        int    fanHops = 0;
        int    fanWalks = 0;
        int    fanCorners = 0;
        int    flagged = 0;
        int    violating = 0;
        int    stale = 0;
        int    kindViolations[6] = { 0 };
        int    kindFlagged[6] = { 0 };
        int    uniform = 0;
        int    spread = 0;
        long   bodyVertices = 0;
        long   fanVertices = 0;
        long   bodyPieces = 0;
        long   fanPieces = 0;
        long   arcCount = 0;
        int    built = 0;
        double worstMs = 0.0;
        double totalMs = 0.0;

        struct WORST
        {
            int                   m_score;
            int                   m_index;
            std::vector<VECTOR2I> m_spine;
        };

        std::vector<WORST> worst;
        std::map<std::string, int> problemKinds;

        // Where a rebuild goes: per phase, with BRAID_PROFILE set in the environment
        const bool profile = getenv( "BRAID_PROFILE" ) != nullptr;
        std::vector<VECTOR2I> worstSpine;

        PNS::BRAID_BUNDLE::ResetProfile();
        PNS::BRAID_BUNDLE::SetProfiling( profile );

        for( int i = 0; i < SPINES; i++ )
        {
            const std::vector<VECTOR2I> spine = stressSpine( rng, i, aF.m_spineStart,
                                                             aF.m_spineEnd, holes );

            // BRAID_QA_STRESS_ONLY=n: that spine only (the ones before drawn, not built)
            if( std::getenv( "BRAID_QA_STRESS_ONLY" )
                && i != std::atoi( std::getenv( "BRAID_QA_STRESS_ONLY" ) ) )
            {
                continue;
            }

            CLOCK::time_point t0 = CLOCK::now();
            BOOST_REQUIRE( placer->SetSpine( spine ) );
            const double ms = std::chrono::duration<double, std::milli>( CLOCK::now() - t0 ).count();

            if( ms > worstMs )
                worstSpine = spine;

            worstMs = std::max( worstMs, ms );
            totalMs += ms;

            const VERDICT v = aF.judge( placer );

            // Pictures of the spines asked for by BRAID_QA_STRESS_PICTURES (band:index, each
            // followed by a comma: "A:43,B:156,"), with the SVG directory set
            if( const char* want = std::getenv( "BRAID_QA_STRESS_PICTURES" ) )
            {
                std::string key = std::string( band.m_name ) + ":" + std::to_string( i ) + ",";

                if( std::string( want ).find( key ) != std::string::npos )
                {
                    aF.picture( placer, caseName() + "_spine_" + band.m_name + "_"
                                                + std::to_string( i ) + "_" + style,
                                        spine, v.m_why );
                }
            }

            padHits += v.m_padHits > 0 ? 1 : 0;
            leftOutSpines += v.m_leftOut > 0 ? 1 : 0;
            leftOutNets += v.m_leftOut;

            if( v.m_leftOut > 0 )
            {
                BOOST_TEST_MESSAGE( "  band " << band.m_name << " spine " << i << " ("
                                    << KIND_NAMES[i % 6] << "): " << v.m_leftOut
                                    << " net ends left out" );
            }

            if( placer->Bundle() )
            {
                built++;

                // Vertices of the chords (what the chord tessellation costs in copper without
                // arcs), and the pieces committed: arcs and straight segments
                for( const PNS::BRAID_BUNDLE::RUN& run : placer->Bundle()->Runs() )
                {
                    for( const PNS::BRAID_BUNDLE::PIECE& piece : run.m_pieces )
                    {
                        if( piece.m_kind != PNS::BRAID_BUNDLE::PIECE_KIND::TRACK )
                            continue;

                        const SHAPE_LINE_CHAIN& chords = piece.m_chords.PointCount() > 0
                                                                 ? piece.m_chords
                                                                 : piece.m_line;

                        ( piece.m_fan ? fanVertices : bodyVertices ) += chords.PointCount();
                        ( piece.m_fan ? fanPieces : bodyPieces ) += piece.m_line.ShapeCount();
                        arcCount += (int) piece.m_line.ArcCount();
                    }
                }

                netEnds += 2 * (int) placer->Bundle()->Runs().size();
                fanHops += placer->Bundle()->FanHops();

                // Fan pieces with a corner: a vertex turning more than one and a half arc
                // steps (curved fans turn at most one at each)
                for( const PNS::BRAID_BUNDLE::RUN& run : placer->Bundle()->Runs() )
                {
                    for( const PNS::BRAID_BUNDLE::PIECE& piece : run.m_pieces )
                    {
                        if( !piece.m_fan || piece.m_kind != PNS::BRAID_BUNDLE::PIECE_KIND::TRACK )
                            continue;

                        const SHAPE_LINE_CHAIN& line = piece.m_chords.PointCount() > 0
                                                               ? piece.m_chords
                                                               : piece.m_line;
                        bool                    corner = false;

                        for( int k = 1; k + 1 < line.PointCount() && !corner; k++ )
                        {
                            const VECTOR2D in( line.CPoint( k ) - line.CPoint( k - 1 ) );
                            const VECTOR2D out( line.CPoint( k + 1 ) - line.CPoint( k ) );
                            const double   turn = std::abs( std::atan2( in.x * out.y - in.y * out.x,
                                                                        in.Dot( out ) ) );

                            corner = turn > 1.5 * placer->FanParams().m_arcStep;
                        }

                        fanCorners += corner;
                    }
                }
                fanWalks += placer->Bundle()->FanWalks();

                if( placer->Bundle()->FanWalks() > 0 )
                {
                    BOOST_TEST_MESSAGE( "  band " << band.m_name << " spine " << i << ": "
                                        << placer->Bundle()->FanWalks() << " walked, spine (IU)" );

                    for( const VECTOR2I& p : spine )
                        BOOST_TEST_MESSAGE( "    " << p.x << " " << p.y );
                }

                // Built at one pitch (no spreads settled, or only so it fits), or spread
                if( placer->Bundle()->UniformPitch() )
                    uniform++;
                else if( !placer->Bundle()->Spreads().empty() )
                    spread++;
            }

            if( placer->Bundle() )
            {
                for( const PNS::BRAID_BUNDLE::PROBLEM& p : placer->Bundle()->Problems() )
                    problemKinds[PNS::BRAID_BUNDLE::ProblemName( p.m_kind )]++;

                for( const PNS::BRAID_EXITS::PROBLEM& p : placer->Bundle()->ExitProblems() )
                    problemKinds[std::string( "exit " ) + PNS::BRAID_EXITS::ProblemName( p.m_kind )]++;

                exitsSeen += (int) placer->Bundle()->Exits().size();
            }

            if( v.Violates() )
            {
                violating++;
                kindViolations[i % 6]++;
                BOOST_TEST_MESSAGE( "band " << band.m_name << " spine " << i << " ("
                                    << KIND_NAMES[i % 6] << ") violates: " << v.m_why
                                    << " spine " << spineText( spine ) );
            }
            else if( v.m_stale )
            {
                stale++;
            }
            else if( v.Clean() )
            {
                clean++;
            }
            else
            {
                flagged++;
                kindFlagged[i % 6]++;
            }

            const int score = v.Violates() ? 1000 + v.m_selfViolations + v.m_unflagged + v.m_fanHits
                                           : ( v.m_problems || v.m_leftOut ? 10 + v.m_boardHits
                                                                             + v.m_leftOut
                                                                           : 0 );

            if( score > 0 )
                worst.push_back( { score, i, spine } );
        }

        BOOST_TEST_MESSAGE( "stress " << aTag << " (" << style << " fans) band " << band.m_name
                            << ": " << SPINES
                            << " spines, " << clean << " clean, " << flagged << " flagged, " << violating
                            << " violating, " << stale << " gave no bundle; rebuild "
                            << totalMs / SPINES << " ms mean, " << worstMs << " ms worst" );

        PNS::BRAID_BUNDLE::SetProfiling( false );

        if( profile )
        {
            BOOST_TEST_MESSAGE( PNS::BRAID_BUNDLE::ProfileText() );

            // The slowest spine again, its probes asked afresh, on its own
            BOOST_REQUIRE( placer->SetSpine( { aF.m_spineStart, aF.m_spineEnd } ) );
            placer->SetProbeCaching( true );
            PNS::BRAID_BUNDLE::ResetProfile();
            PNS::BRAID_BUNDLE::SetProfiling( true );

            CLOCK::time_point t0 = CLOCK::now();
            BOOST_REQUIRE( placer->SetSpine( worstSpine ) );
            const double ms = std::chrono::duration<double, std::milli>( CLOCK::now() - t0 ).count();

            PNS::BRAID_BUNDLE::SetProfiling( false );
            BOOST_TEST_MESSAGE( "  the slowest spine again: " << ms << " ms, spine "
                                << spineText( worstSpine ) << "\n"
                                << PNS::BRAID_BUNDLE::ProfileText() );

            // BRAID_QA_REPEAT=n: that spine n times more, from the straight one each time (to
            // look at it with a sampling profiler)
            if( const char* repeat = std::getenv( "BRAID_QA_REPEAT" ) )
            {
                for( int k = 0; k < std::atoi( repeat ); k++ )
                {
                    BOOST_REQUIRE( placer->SetSpine( { aF.m_spineStart, aF.m_spineEnd } ) );
                    BOOST_REQUIRE( placer->SetSpine( worstSpine ) );
                }
            }
        }

        BOOST_TEST_MESSAGE( "  " << spread << " spread round their vias, " << uniform
                            << " at one pitch throughout; " << exitsSeen
                            << " nets left along the way (peel-offs)" );

        BOOST_TEST_MESSAGE( "  vertices per bundle: " << ( built ? bodyVertices / built : 0 )
                            << " in the body, " << ( built ? fanVertices / built : 0 )
                            << " in the fans; pieces committed (arcs "
                            << ( placer->FanParams().m_arcs ? "on" : "off" ) << "): "
                            << ( built ? bodyPieces / built : 0 ) << " in the body, "
                            << ( built ? fanPieces / built : 0 ) << " in the fans, "
                            << ( built ? arcCount / built : 0 ) << " of them arcs" );

        BOOST_TEST_MESSAGE( "  " << padHits << " ran the body over a bundle net's own pad; "
                            << leftOutSpines << " left nets out (" << leftOutNets << " of "
                            << netEnds << " net ends, "
                            << ( netEnds ? 100.0 * leftOutNets / netEnds : 0.0 ) << "%); "
                            << fanHops << " fan hops, " << fanWalks << " fan walks, "
                            << fanCorners << " fan pieces with a corner" );

        for( int k = 0; k < 6; k++ )
        {
            BOOST_TEST_MESSAGE( "  " << KIND_NAMES[k] << ": " << kindFlagged[k] << " flagged, "
                                     << kindViolations[k] << " violating" );
        }

        for( const auto& [name, count] : problemKinds )
            BOOST_TEST_MESSAGE( "  problem " << name << ": " << count );

        BOOST_CHECK_EQUAL( violating, 0 );

        // Pictures of the worst: the violators first, then the flagged
        if( BRAID_QA::SVG::Enabled() )
        {
            std::stable_sort( worst.begin(), worst.end(),
                              []( const WORST& aA, const WORST& aB )
                              {
                                  return aA.m_score > aB.m_score;
                              } );

            for( size_t k = 0; k < worst.size() && k < 6; k++ )
            {
                BOOST_REQUIRE( placer->SetSpine( worst[k].m_spine ) );

                const VERDICT v = aF.judge( placer );
                std::ostringstream name;
                name << caseName() << "_" << band.m_name << "_" << worst[k].m_index;

                aF.picture( placer, name.str(), worst[k].m_spine,
                            std::string( KIND_NAMES[worst[k].m_index % 6] ) + ": "
                                    + ( v.Violates() ? "VIOLATES " + v.m_why : "flagged" )
                                    + " spine " + spineText( worst[k].m_spine ) );
            }
        }

        aF.m_router.AbortPlacement();
        aF.m_router.StopRouting();
        BOOST_CHECK_EQUAL( aF.m_iface.m_commits, 0 );
    }
}

/**
 * The digests (BRAID_QA::Digest()) of PURE_SPINES seeded stress spines of band A, built in the
 * order aOrder (indices into the spines), each after the straight spine (so no detour hints
 * carry over from the spine before).  aCaching and aShortCuts as the
 * placer's.  Returns the digest per spine index.
 */
constexpr int PURE_SPINES = 36;

std::vector<std::string> pureDigests( GEOMETRY_FIXTURE& aF, const std::vector<int>& aOrder,
                                      bool aCaching, bool aShortCuts )
{
    // Band A of the 2-layer board, then the peel-offs board's bus (three nets leaving each
    // side): PURE_SPINES spines each, the digests one after the other
    std::vector<std::string> out;

    for( const wxString& board : { wxString( wxT( "braid_test/braid_test" ) ),
                                   wxString( wxT( "braid_peel/braid_peel" ) ) } )
    {
        aF.setUp( board );

        PNS::BRAID_PLACER*          placer = aF.begin( wxT( "J1" ), wxT( "J2" ) );
        const std::vector<VECTOR2I> holes = aF.throughCopper();
        RNG                         rng( 20261110u );
        std::vector<std::vector<VECTOR2I>> spines;

        for( int i = 0; i < PURE_SPINES; i++ )
            spines.push_back( stressSpine( rng, i, aF.m_spineStart, aF.m_spineEnd, holes ) );

        placer->SetProbeCaching( aCaching );
        placer->SetShortCuts( aShortCuts );

        std::vector<std::string> digests( PURE_SPINES );

        for( int i : aOrder )
        {
            // The detour hints are the bundle on show's (hysteresis, by design): the straight
            // spine first, which passes nothing, so every spine starts with none
            BOOST_REQUIRE( placer->SetSpine( { aF.m_spineStart, aF.m_spineEnd } ) );
            BOOST_REQUIRE( placer->Bundle() && placer->Bundle()->Deflections().empty() );
            BOOST_REQUIRE( placer->SetSpine( spines[i] ) );
            digests[i] = placer->Bundle() && !placer->IsBundleStale()
                                 ? BRAID_QA::DigestText( *placer->Bundle() )
                                 : "none";

            if( std::getenv( "BRAID_QA_PURE_DUMP" ) && placer->Bundle() )
            {
                std::ofstream dump( std::string( std::getenv( "BRAID_QA_PURE_DUMP" ) ) + "_"
                                    + std::to_string( out.size() ) + "_"
                                    + std::to_string( aOrder.front() ) + "_" + std::to_string( i ) );
                dump << BRAID_QA::DumpText( *placer->Bundle() );
            }
        }

        aF.m_router.AbortPlacement();
        aF.m_router.StopRouting();
        out.insert( out.end(), digests.begin(), digests.end() );
    }

    return out;
}

} // namespace


BOOST_FIXTURE_TEST_SUITE( PnsBraidGeometry, GEOMETRY_FIXTURE )


/**
 * The stress test.  Per band, SPINES seeded spines through the real placer; every one judged.
 * Prints the rates per band and per kind; any violation fails.
 */
BOOST_AUTO_TEST_CASE( Stress )
{
    stress( *this, wxT( "braid_test/braid_test" ), "2 layers" );
}


/**
 * The stress test on the peel-offs board (braid_peel): seeded spines along the bus (band P, three
 * nets leaving each side) and band Q (a net crossing before it leaves).  Same invariants: the
 * peels are fan pieces, judged as the fans are.
 */
BOOST_AUTO_TEST_CASE( StressPeel )
{
    stress( *this, wxT( "braid_peel/braid_peel" ), "peel-offs",
            { { "P", "J1", "J2" }, { "Q", "J3", "J4" } }, 120 );
}


/**
 * The stress test on the 4-layer board (braid_test4), the layer pair F.Cu + In2.Cu: blind vias
 * F.Cu-In2.Cu, the In1.Cu copper under bands A and B in their way, the B.Cu copper under band B
 * not.  Same spines, same invariants.
 */
BOOST_AUTO_TEST_CASE( StressFourLayers )
{
    m_pair = std::make_pair( F_Cu, In2_Cu );
    stress( *this, wxT( "braid_test4/braid_test4" ), "4 layers F.Cu + In2.Cu" );
}


/**
 * The same on the pair F.Cu + In1.Cu: the In1.Cu copper under bands A and B is now on the
 * bundle's own other layer, where its stages and underpasses run, not only in its vias' way.
 */
BOOST_AUTO_TEST_CASE( StressFourLayersIn1 )
{
    m_pair = std::make_pair( F_Cu, In1_Cu );
    stress( *this, wxT( "braid_test4/braid_test4" ), "4 layers F.Cu + In1.Cu" );
}


/**
 * The fan's walk (PNS walkaround) earns its keep: band A's stress spine 60 ends with one net
 * whose pad no shape and no hop reaches clean, and the walk does, in both fan styles.  Without
 * the walk (and, curved, without the staircase's shapes to fall back on) that net is left out.
 * Nothing drawn collides either way.
 */
BOOST_AUTO_TEST_CASE( FanWalkReachesWhatNothingElseDoes )
{
    using CLOCK = std::chrono::steady_clock;

    const std::vector<VECTOR2I> spine = { VECTOR2I( 55000000, 60890000 ),
                                          VECTOR2I( 58667084, 50576206 ),
                                          VECTOR2I( 90153344, 70288288 ),
                                          VECTOR2I( 145000000, 60890000 ) };

    for( PNS::BRAID_FAN_PARAMS::STYLE style : { PNS::BRAID_FAN_PARAMS::STYLE::CURVED,
                                                PNS::BRAID_FAN_PARAMS::STYLE::STAIRCASE } )
    {
        const bool curved = style == PNS::BRAID_FAN_PARAMS::STYLE::CURVED;

        BOOST_TEST_CONTEXT( ( curved ? "curved" : "staircase" ) )
        {
            setUp();

            PNS::BRAID_PLACER*    placer = begin( wxT( "J1" ), wxT( "J2" ) );
            PNS::BRAID_FAN_PARAMS fan;

            // The walk alone: no escape vias beside the pad, which reach it too
            fan.m_style = style;
            fan.m_viaFan = false;
            fan.m_escapeSpots = 0;
            placer->SetFanParams( fan );

            CLOCK::time_point t0 = CLOCK::now();
            BOOST_REQUIRE( placer->SetSpine( spine ) );
            const double ms =
                    std::chrono::duration<double, std::milli>( CLOCK::now() - t0 ).count();

            BOOST_REQUIRE( placer->Bundle() );

            const VERDICT walked = judge( placer );
            const int     gaps = (int) placer->Bundle()->FanGaps().size();

            picture( placer, caseName() + ( curved ? "_curved" : "_staircase" ), spine );
            BOOST_CHECK_MESSAGE( !walked.Violates(), walked.m_why );
            BOOST_CHECK_GE( placer->Bundle()->FanWalks(), 1 );

            fan.m_walk = false;
            fan.m_sharpFallback = false;
            placer->SetFanParams( fan );
            BOOST_REQUIRE( placer->Bundle() );

            const VERDICT without = judge( placer );

            BOOST_CHECK_MESSAGE( !without.Violates(), without.m_why );
            BOOST_CHECK_EQUAL( placer->Bundle()->FanWalks(), 0 );
            BOOST_CHECK_GT( (int) placer->Bundle()->FanGaps().size(), gaps );

            BOOST_TEST_MESSAGE( ( curved ? "curved" : "staircase" ) << ": " << gaps
                                << " left out with the walk (rebuild " << ms << " ms), "
                                << placer->Bundle()->FanGaps().size() << " without" );

            m_router.AbortPlacement();
            m_router.StopRouting();
        }
    }
}


/**
 * Lane spacing, before and after, on bands A, B and C of the 2-layer board: the bundle at one
 * pitch throughout (as before) and spread only round its vias (now).  For the band's straight
 * spine: the width on a plain stretch and at the stages, the vias, the track length.  Over the
 * stress test's spines: clean and flagged, detours and their shifts, the track length, the
 * rebuild time.  Reports only, and the two must both keep every invariant.
 */
BOOST_AUTO_TEST_CASE( LaneSpacingReport )
{
    using CLOCK = std::chrono::steady_clock;

    struct BAND
    {
        const char* m_name;
        const char* m_from;
        const char* m_to;
    };

    auto copperWidth =
            [&]( const PNS::BRAID_BUNDLE& aBundle, double aS )
            {
                double widest = 0.0;

                for( const PNS::BRAID_BUNDLE::RUN& a : aBundle.Runs() )
                {
                    for( const PNS::BRAID_BUNDLE::RUN& b : aBundle.Runs() )
                    {
                        const VECTOR2I d = aBundle.LanePoint( a.m_net, aS )
                                           - aBundle.LanePoint( b.m_net, aS );
                        widest = std::max( widest, (double) d.EuclideanNorm() );
                    }
                }

                return ( widest + m_router.Sizes().TrackWidth() ) / 1e6;
            };

    auto trackLength =
            []( const PNS::BRAID_BUNDLE& aBundle )
            {
                double length = 0.0;

                for( const PNS::BRAID_BUNDLE::RUN& run : aBundle.Runs() )
                {
                    for( const PNS::BRAID_BUNDLE::PIECE& piece : run.m_pieces )
                    {
                        if( piece.m_kind == PNS::BRAID_BUNDLE::PIECE_KIND::TRACK )
                            length += piece.m_line.Length();
                    }
                }

                return length / 1e6;
            };

    // The middle of the longest stretch no spread reaches
    auto plain =
            []( const PNS::BRAID_BUNDLE& aBundle )
            {
                double from = 0.0;
                double best = -1.0;
                double at = aBundle.Length() / 2.0;

                auto gap =
                        [&]( double aA, double aB )
                        {
                            aA = std::max( aA, 0.0 );
                            aB = std::min( aB, aBundle.Length() );

                            if( aB - aA > best )
                            {
                                best = aB - aA;
                                at = ( aA + aB ) / 2.0;
                            }
                        };

                for( const PNS::BRAID_BUNDLE::SPREAD& z : aBundle.Spreads() )
                {
                    gap( from, z.m_in );
                    from = z.m_out;
                }

                gap( from, aBundle.Length() );
                return at;
            };

    for( const BAND& band : { BAND{ "A", "J1", "J2" }, BAND{ "B", "J3", "J4" },
                              BAND{ "C", "J5", "J6" } } )
    {
        for( bool uniform : { true, false } )
        {
            const char* mode = uniform ? "before (one pitch)" : "after (spread at vias)";

            setUp();

            PNS::BRAID_PLACER* placer = begin( band.m_from, band.m_to );
            placer->SetUniformPitch( uniform );

            const std::vector<VECTOR2I> straight = { m_spineStart, m_spineEnd };
            BOOST_REQUIRE( placer->SetSpine( straight ) );
            BOOST_REQUIRE( placer->Bundle() );

            const PNS::BRAID_BUNDLE& b = *placer->Bundle();
            std::ostringstream       stages;

            for( const PNS::BRAID_BUNDLE::WINDOW& w : b.Windows() )
                stages << " " << copperWidth( b, ( w.m_s0 + w.m_s1 ) / 2.0 );

            for( const PNS::BRAID_BUNDLE::WINDOW& w : b.Windows() )
            {
                const VECTOR2I mid = b.PointAt( ( w.m_s0 + w.m_s1 ) / 2.0 );
                BOOST_TEST_MESSAGE( "band " << band.m_name << " stage " << w.m_stage << " middle at "
                                    << mid.x / 1e6 << " " << mid.y / 1e6 << " mm" );
            }

            picture( placer, caseName() + "_" + band.m_name + ( uniform ? "_before" : "_after" ),
                     straight, mode );

            BOOST_TEST_MESSAGE( "band " << band.m_name << " " << mode << ": " << b.Runs().size()
                                << " nets, straight spine: width on a plain stretch "
                                << copperWidth( b, plain( b ) ) << " mm, at the stages"
                                << stages.str() << " mm; " << b.ViaCount() << " vias, track "
                                << trackLength( b ) << " mm, " << b.Spreads().size()
                                << " spreads, ramp " << b.RampLength() / 1e6 << " mm, fits "
                                << b.Fits() );

            // The stress test's spines
            const std::vector<VECTOR2I> holes = throughCopper();
            RNG                         rng( 20261109u + band.m_name[0] );

            int    clean = 0;
            int    flagged = 0;
            int    violating = 0;
            int    detours = 0;
            int    fellBack = 0;
            double shifts = 0.0;
            double widest = 0.0;
            double length = 0.0;
            double totalMs = 0.0;
            double plainWidth = 0.0;
            int    bundles = 0;

            for( int i = 0; i < 240; i++ )
            {
                const std::vector<VECTOR2I> spine = stressSpine( rng, i, m_spineStart,
                                                                 m_spineEnd, holes );

                CLOCK::time_point t0 = CLOCK::now();
                BOOST_REQUIRE( placer->SetSpine( spine ) );
                totalMs += std::chrono::duration<double, std::milli>( CLOCK::now() - t0 ).count();

                const VERDICT v = judge( placer );

                if( v.Violates() )
                {
                    violating++;
                    BOOST_TEST_MESSAGE( "  spine " << i << " violates: " << v.m_why );
                }
                else if( v.Clean() )
                {
                    clean++;
                }
                else if( !v.m_stale )
                {
                    flagged++;
                }

                if( const PNS::BRAID_BUNDLE* bundle = placer->Bundle() )
                {
                    bundles++;
                    length += trackLength( *bundle );
                    plainWidth += copperWidth( *bundle, plain( *bundle ) );
                    fellBack += !uniform && bundle->UniformPitch();

                    for( const PNS::BRAID_BUNDLE::DEFLECTION& d : bundle->Deflections() )
                    {
                        detours++;
                        shifts += std::abs( d.m_shift ) / 1e6;
                        widest = std::max( widest, std::abs( d.m_shift ) / 1e6 );
                    }
                }
            }

            BOOST_TEST_MESSAGE( "  stress spines: " << clean << " clean, " << flagged
                                << " flagged, " << violating << " violating; " << fellBack
                                << " fell back to one pitch; " << detours << " detours, mean shift "
                                << ( detours ? shifts / detours : 0.0 ) << " mm, largest "
                                << widest << " mm; mean width on a plain stretch "
                                << ( bundles ? plainWidth / bundles : 0.0 )
                                << " mm; track " << length << " mm in all; rebuild "
                                << totalMs / 240 << " ms mean" );

            BOOST_CHECK_EQUAL( violating, 0 );

            m_router.AbortPlacement();
            m_router.StopRouting();
        }
    }
}


/**
 * The user's first fault: vertices dragged close together, closer than the bundle is wide,
 * folded the lanes over each other.  A sharp zigzag of three vertices 2 mm apart, a vertex with
 * a twin a third of a millimetre off it, a spine running back over itself 3.5 mm off, and a Z
 * whose legs are 2.5 mm apart (U-turns tighter than the bundle can make).  No copper through
 * itself; what could not be followed is reported.
 */
BOOST_AUTO_TEST_CASE( BandAFoldedByCloseVertices )
{
    setUp();

    PNS::BRAID_PLACER* placer = begin( wxT( "J1" ), wxT( "J2" ) );

    const std::vector<std::vector<VECTOR2I>> spines = {
        { m_spineStart, at( 76, 56 ), at( 78, 66 ), at( 80, 56 ), m_spineEnd },
        { m_spineStart, at( 70, 60 ), at( 70.3, 60.2 ), at( 72, 52 ), at( 100, 70 ), m_spineEnd },
        { m_spineStart, at( 75, 58 ), at( 110, 58.5 ), at( 76, 62 ), m_spineEnd },
        { m_spineStart, at( 120, 57 ), at( 80, 59.5 ), m_spineEnd }
    };

    for( size_t k = 0; k < spines.size(); k++ )
    {
        BOOST_TEST_CONTEXT( "spine " << spineText( spines[k] ) )
        {
            BOOST_REQUIRE( placer->SetSpine( spines[k] ) );

            const VERDICT v = judge( placer );

            std::ostringstream problems;

            for( const PNS::BRAID_BUNDLE::PROBLEM& p : placer->Bundle()->Problems() )
                problems << PNS::BRAID_BUNDLE::ProblemName( p.m_kind ) << "; ";

            BOOST_TEST_MESSAGE( "closest same-layer approach " << v.m_minGap << ", need "
                                << spacing() << "; problems: " << problems.str() << v.m_why );
            picture( placer, caseName() + "_" + std::to_string( k ), spines[k] );

            BOOST_CHECK_EQUAL( v.m_selfViolations, 0 );
            BOOST_CHECK( !v.Violates() );
        }
    }

    m_router.AbortPlacement();
    m_router.StopRouting();
}


/**
 * The user's second fault, and requirement B: what the bundle does at a hole depends only on
 * the spine near it.  Band A bent before H2 so the bundle must pass H2; a vertex 30 mm and
 * more upstream is moved up and down in half-millimetre steps, its stretch crossing H1 on the
 * way.  The spine within 9 mm of H2 must be the same at every step, and never blocked; the
 * pieces within 6 mm of it too, at every step where no stage's spread reaches them (a stage's
 * place depends on the whole spine, and its spread with it).  (Not 12 mm: the corner at
 * (100, 63), 12.4 mm off, ends the moved vertex's segment, and its fillet turns with it; once
 * the narrow bundle passes H1 without a detour that fillet reaches 11.6 mm of H2.)  Nor where a
 * stage moved across H2.  Spines are compared to a micron, pieces to 0.3 micron.  A step
 * built at one pitch throughout where the reference is not (or the other way) is a switch of
 * the whole bundle, not local by design: counted, not compared.
 */
BOOST_AUTO_TEST_CASE( BandAFarEditLeavesHoleAlone )
{
    setUp();

    PNS::BRAID_PLACER* placer = begin( wxT( "J1" ), wxT( "J2" ) );
    const VECTOR2I     h2 = at( 112, 66 );
    const int          radius = pcbIUScale.mmToIU( 6 );

    std::vector<VECTOR2I> spine = { m_spineStart, at( 70, 60 ), at( 100, 63 ), m_spineEnd };

    BOOST_REQUIRE( placer->SetSpine( spine ) );
    BOOST_REQUIRE( placer->Bundle() );

    const auto reference = near( *placer->Bundle(), h2, radius );
    const auto refSpine = spineNear( *placer->Bundle(), h2, 3 * radius / 2 );
    const bool refSpread = spreadNear( *placer->Bundle(), h2, radius );
    const bool refUniform = placer->Bundle()->UniformPitch();
    const int  refStages = stagesBefore( *placer->Bundle(), h2 );
    int        changed = 0;
    int        spineChanged = 0;
    int        spread = 0;
    int        switched = 0;
    int        blocked = 0;

    BOOST_TEST_MESSAGE( reference.size() << " pieces near H2; "
                        << placer->Bundle()->Deflections().size() << " detours; bundle width "
                        << placer->Bundle()->Width() / 1e6 << " mm, detour reach "
                        << placer->Bundle()->DetourReach() / 1e6 << " mm" );
    picture( placer, caseName() + "_reference", spine );

    for( double y = 50.0; y <= 70.0; y += 0.5 )
    {
        spine[1] = at( 70, y );
        BOOST_REQUIRE( placer->SetSpine( spine ) );
        BOOST_REQUIRE( placer->Bundle() );

        const PNS::BRAID_BUNDLE* bundle = placer->Bundle();

        for( const PNS::BRAID_BUNDLE::PROBLEM& p : bundle->Problems() )
        {
            if( p.m_kind == PNS::BRAID_BUNDLE::PROBLEM_KIND::BLOCKED_BOTH
                && ( bundle->PointAt( ( p.m_s0 + p.m_s1 ) / 2 ) - h2 ).EuclideanNorm() < radius )
            {
                blocked++;
            }
        }

        if( bundle->UniformPitch() != refUniform )
        {
            switched++;
            continue;
        }

        if( !sameSpine( spineNear( *bundle, h2, 3 * radius / 2 ), refSpine ) && spineChanged++ < 3 )
            BOOST_TEST_MESSAGE( "vertex at y " << y << ": the spine near H2 changed" );

        if( refSpread || spreadNear( *bundle, h2, radius )
            || stagesBefore( *bundle, h2 ) != refStages )
        {
            spread++;
        }
        else if( !sameNear( near( *bundle, h2, radius ), reference ) )
        {
            if( changed++ < 3 )
            {
                BOOST_TEST_MESSAGE( "vertex at y " << y << ": the pieces near H2 changed" );
                picture( placer, caseName() + "_changed_" + std::to_string( changed ), spine );
            }
        }
    }

    BOOST_TEST_MESSAGE( "far edits: H2's spine changed " << spineChanged << " times, its pieces "
                        << changed << " times (" << spread << " steps with a stage's spread near "
                        "it not compared, " << switched << " at the other pitch mode), blocked at "
                        "H2 " << blocked << " times" );
    BOOST_CHECK_EQUAL( spineChanged, 0 );
    BOOST_CHECK_EQUAL( changed, 0 );
    BOOST_CHECK_EQUAL( blocked, 0 );

    m_router.AbortPlacement();
    m_router.StopRouting();
}


/**
 * Requirement B, during a drag: a vertex swept across H1 and back in quarter-millimetre steps.
 * The side of H1 the bundle passes on flips at most once per pass (hysteresis in the placer
 * keeps it from flip-flopping where both sides are equally good).
 */
BOOST_AUTO_TEST_CASE( BandASweepAcrossHole )
{
    setUp();

    PNS::BRAID_PLACER* placer = begin( wxT( "J1" ), wxT( "J2" ) );
    const VECTOR2I     h1 = at( 88, 57 );

    std::vector<VECTOR2I> spine = { m_spineStart, at( 88, 49 ), m_spineEnd };
    BOOST_REQUIRE( placer->SetSpine( spine ) );

    // The side of H1 the rounded spine passes on: where it crosses the vertical through H1
    auto sideOf =
            [&]( const PNS::BRAID_BUNDLE& aBundle )
            {
                const std::vector<VECTOR2I>& pts = aBundle.RoundedSpine();
                double                       best = std::numeric_limits<double>::max();
                int                          side = 0;

                for( size_t i = 0; i + 1 < pts.size(); i++ )
                {
                    const VECTOR2I a = pts[i];
                    const VECTOR2I b = pts[i + 1];

                    if( ( a.x - h1.x ) * (double) ( b.x - h1.x ) > 0.0 || a.x == b.x )
                        continue;

                    const double y = a.y + ( b.y - a.y ) * double( h1.x - a.x ) / ( b.x - a.x );

                    if( std::abs( y - h1.y ) < best )
                    {
                        best = std::abs( y - h1.y );
                        side = y < h1.y ? -1 : 1;
                    }
                }

                return side;
            };

    int totalFlips = 0;
    int blocked = 0;
    int pass = 0;

    for( double dir : { 1.0, -1.0 } )
    {
        int flips = 0;
        int last = 0;

        for( int k = 0; k <= 64; k++ )
        {
            const double y = dir > 0 ? 49.0 + 0.25 * k : 65.0 - 0.25 * k;

            spine[1] = at( 88, y );
            BOOST_REQUIRE( placer->SetSpine( spine ) );
            BOOST_REQUIRE( placer->Bundle() );

            const int side = sideOf( *placer->Bundle() );
            blocked += placer->Bundle()->BlockedBothCount() > 0 ? 1 : 0;

            if( last != 0 && side != 0 && side != last )
            {
                flips++;
                BOOST_TEST_MESSAGE( "pass " << pass << ": side flips at y " << y );
                picture( placer, caseName() + "_pass" + std::to_string( pass ) + "_flip"
                                         + std::to_string( flips ),
                         spine );
            }

            if( side != 0 )
                last = side;
        }

        BOOST_TEST_MESSAGE( "pass " << pass << ": " << flips << " flips" );
        BOOST_CHECK_LE( flips, 1 );
        totalFlips += flips;
        pass++;
    }

    BOOST_TEST_MESSAGE( "sweep: " << totalFlips << " flips over two passes, blocked on both "
                        "layers at " << blocked << " of 130 steps" );

    m_router.AbortPlacement();
    m_router.StopRouting();
}


/**
 * Requirement B over random spines on band A: vertices at 58 to 64 and 64 to 70 mm across, up
 * to two more further on.  For each hole within 10 mm of the bundle, on the third drawn
 * segment or later and 40 mm or more along the drawn spine past the second vertex (where the
 * moved vertex's segment ends), the first vertex is moved up or down in twelve half-millimetre
 * steps: the rounded spine within 12 mm of the hole must not change at any step (to a micron),
 * nor the pieces within 6 mm of it (to 0.3 micron) where no stage's spread reaches them and no
 * stage moved across the hole (a stage's place depends on the whole spine: which lanes the nets
 * ride at the hole changes with it, by design).  The detour hints are settled on each spine first (hysteresis is
 * path-dependent by design).
 */
BOOST_AUTO_TEST_CASE( BandARandomFarEdits )
{
    setUp();

    PNS::BRAID_PLACER* placer = begin( wxT( "J1" ), wxT( "J2" ) );
    RNG                rng( 7u );
    const VECTOR2I     holes[2] = { at( 88, 57 ), at( 112, 66 ) };
    const double       FAR = 40.0;
    int                cases = 0;
    int                broken = 0;
    int                switched = 0;

    // BRAID_QA_TRIALS: fewer trials, for a quick look (the checks below then may not hold)
    const int trials = std::getenv( "BRAID_QA_TRIALS" ) ? std::atoi( std::getenv( "BRAID_QA_TRIALS" ) )
                                                        : 200;

    for( int trial = 0; trial < trials; trial++ )
    {
        std::vector<VECTOR2I> spine = { m_spineStart,
                                        at( rng.Uniform( 58, 64 ), rng.Uniform( 50, 72 ) ),
                                        at( rng.Uniform( 64, 70 ), rng.Uniform( 52, 70 ) ) };
        const int             inner = rng.Int( 0, 2 );
        std::vector<double>   xs;

        for( int k = 0; k < inner; k++ )
            xs.push_back( rng.Uniform( 75, 140 ) );

        std::sort( xs.begin(), xs.end() );

        for( double x : xs )
            spine.push_back( at( x, rng.Uniform( 52, 70 ) ) );

        spine.push_back( m_spineEnd );

        // BRAID_QA_TRIAL=n: that trial only (the spines before it drawn, not built)
        if( std::getenv( "BRAID_QA_TRIAL" ) && trial != std::atoi( std::getenv( "BRAID_QA_TRIAL" ) ) )
            continue;

        // Twice, so the detour hints are this spine's own
        std::vector<VECTOR2I> nudged = spine;
        nudged[1] += VECTOR2I( 1, 0 );
        BOOST_REQUIRE( placer->SetSpine( nudged ) );
        logDigest( placer, "t" + std::to_string( trial ) + " nudged" );
        BOOST_REQUIRE( placer->SetSpine( spine ) );
        logDigest( placer, "t" + std::to_string( trial ) + " spine" );

        if( !placer->Bundle() )
            continue;

        for( const VECTOR2I& h : holes )
        {
            double dist = 0.0;
            placer->Bundle()->ArclengthAt( h, &dist );

            if( dist > pcbIUScale.mmToIU( 10 ) )
                continue;

            // Along the drawn spine: the hole's foot at least FAR past the second vertex, where
            // the moved vertex's segment ends
            double along = 0.0;
            double foot = -1.0;
            double best = std::numeric_limits<double>::max();
            int    seg = -1;

            for( size_t j = 0; j + 1 < spine.size(); j++ )
            {
                const SEG    sg( spine[j], spine[j + 1] );
                const double d = sg.Distance( h );

                if( d < best )
                {
                    best = d;
                    seg = (int) j;
                    foot = along + ( sg.NearestPoint( h ) - spine[j] ).EuclideanNorm();
                }

                along += sg.Length();
            }

            const double v2 = ( spine[1] - spine[0] ).EuclideanNorm()
                              + ( spine[2] - spine[1] ).EuclideanNorm();

            if( seg < 2 || foot - v2 < pcbIUScale.mmToIU( FAR ) )
                continue;

            const int  r6 = pcbIUScale.mmToIU( 6 );
            const auto ref = near( *placer->Bundle(), h, r6 );
            const auto refSpine = spineNear( *placer->Bundle(), h, 2 * r6 );
            const bool refSpread = spreadNear( *placer->Bundle(), h, r6 );
            const bool refUniform = placer->Bundle()->UniformPitch();
            const int  refStages = stagesBefore( *placer->Bundle(), h );
            int        changes = 0;

            cases++;

            for( int k = 1; k <= 12; k++ )
            {
                std::vector<VECTOR2I> moved = spine;
                moved[1] += VECTOR2I( 0, pcbIUScale.mmToIU( 0.5 * k ) * ( trial % 2 ? 1 : -1 ) );
                BOOST_REQUIRE( placer->SetSpine( moved ) );
                logDigest( placer, "t" + std::to_string( trial ) + " k" + std::to_string( k ) );
                BOOST_REQUIRE( placer->Bundle() );

                const PNS::BRAID_BUNDLE& b = *placer->Bundle();

                if( std::getenv( "BRAID_QA_TRIAL" ) )
                {
                    std::ostringstream d;
                    d << "  k" << k << " ends " << b.EndSpread( 0 ) << b.EndSpread( 1 ) << " trim "
                      << b.TrimStart() << " " << b.TrimEnd() << " defl";

                    for( const VECTOR2I& q : b.DeflectedSpine() )
                        d << " " << q.x << "," << q.y;

                    BOOST_TEST_MESSAGE( d.str() );
                }

                const bool piecesCount = !refSpread && !spreadNear( b, h, r6 )
                                         && stagesBefore( b, h ) == refStages;

                // A switch to or from one pitch throughout changes the whole bundle by design
                if( b.UniformPitch() != refUniform )
                {
                    switched++;
                    continue;
                }

                if( ( piecesCount && !sameNear( near( b, h, r6 ), ref ) )
                    || !sameSpine( spineNear( b, h, 2 * r6 ), refSpine ) )
                {
                    changes++;

                    if( std::getenv( "BRAID_QA_TRIAL" ) )
                    {
                        const auto now = near( b, h, r6 );
                        const auto nowSpine = spineNear( b, h, 2 * r6 );

                        BOOST_TEST_MESSAGE( "  step " << k << ": spine near " << nowSpine.size()
                                            << " points (was " << refSpine.size() << "), pieces "
                                            << now.size() << " (was " << ref.size() << ")" );

                        for( size_t q = 0; q < std::min( now.size(), ref.size() ); q++ )
                        {
                            if( !sameNear( { now[q] }, { ref[q] } ) )
                            {
                                const auto& [n0, l0, a0, b0] = ref[q];
                                const auto& [n1, l1, a1, b1] = now[q];
                                BOOST_TEST_MESSAGE( "    first: net " << n0 << " L" << l0 << " "
                                                    << a0 << " " << b0 << " now net " << n1 << " L"
                                                    << l1 << " " << a1 << " " << b1 );
                                break;
                            }
                        }
                    }
                }
            }

            if( changes > 0 )
            {
                broken++;
                BOOST_TEST_MESSAGE( "trial " << trial << ": the bundle near " << h
                                    << " changed at " << changes << " of 12 far edits; spine "
                                    << spineText( spine ) );
            }

            BOOST_REQUIRE( placer->SetSpine( spine ) );
        }
    }

    BOOST_TEST_MESSAGE( "random far edits: " << cases << " spine and hole pairs, " << broken
                        << " changed near the hole; " << switched << " edits switched the pitch "
                        "mode (not compared)" );
    BOOST_CHECK_GT( cases, 30 );
    BOOST_CHECK_EQUAL( broken, 0 );

    m_router.AbortPlacement();
    m_router.StopRouting();
}


/**
 * A bundle is a pure function of what it is given (problem 1 of the robustness round): the same
 * spines built in one order, again in the reverse order with the probe cache and the fans of the
 * previous bundle out of play, and once more in a fresh process, give the same copper to the
 * IU.  Before, a delta fan read past its chords (DeltaCurves) and the fan walk took obstacles in
 * address order under a wall-clock timeout, so a build could differ from run to run.
 */
BOOST_AUTO_TEST_CASE( BuildsArePure )
{
    std::vector<int> order;

    for( int i = 0; i < PURE_SPINES; i++ )
        order.push_back( i );

    const std::vector<std::string> first = pureDigests( *this, order, true, true );

    std::reverse( order.begin(), order.end() );

    // Reversed (the fans of the bundle before, the probe cache and the memos all hold other
    // things), then without the probe cache, then without the short cuts too
    int differ = 0;

    for( const auto& [caching, shortCuts, words] :
         { std::make_tuple( true, true, "reversed" ),
           std::make_tuple( false, true, "reversed, uncached" ),
           std::make_tuple( false, false, "reversed, uncached, no short cuts" ) } )
    {
        const std::vector<std::string> again = pureDigests( *this, order, caching, shortCuts );

        for( int i = 0; i < (int) first.size(); i++ )
        {
            if( first[i] != again[i] )
            {
                differ++;
                BOOST_TEST_MESSAGE( "spine " << i << ": " << first[i] << " in order, " << again[i]
                                    << " " << words );
            }
        }
    }

    // A fresh process: this binary again, running PureBuildsChild, which writes its digests
    const std::string file = std::string( std::getenv( "TMPDIR" ) ? std::getenv( "TMPDIR" ) : "/tmp" )
                             + "/braid_pure_" + std::to_string( (long) getpid() ) + ".txt";
    const std::string self = boost::unit_test::framework::master_test_suite().argv[0];
    const std::string command = "BRAID_QA_PURE_CHILD='" + file + "' '" + self
                                + "' --run_test=PnsBraidGeometry/PureBuildsChild > /dev/null 2>&1";

    BOOST_REQUIRE_EQUAL( std::system( command.c_str() ), 0 );

    std::ifstream            in( file );
    std::vector<std::string> child;
    std::string              line;

    while( std::getline( in, line ) )
        child.push_back( line );

    std::remove( file.c_str() );
    BOOST_REQUIRE_EQUAL( child.size(), first.size() );

    int differChild = 0;

    for( int i = 0; i < (int) first.size(); i++ )
    {
        if( first[i] != child[i] )
        {
            differChild++;
            BOOST_TEST_MESSAGE( "spine " << i << ": " << first[i] << " here, " << child[i]
                                << " in a fresh process" );
        }
    }

    int none = (int) std::count( first.begin(), first.end(), std::string( "none" ) );

    BOOST_TEST_MESSAGE( "pure builds: " << first.size() << " spines, band A and the peel bus ("
                        << none << " gave no bundle), "
                        << differ << " differ reversed (cached or not, short cuts or not), " << differChild
                        << " differ in a fresh process" );
    BOOST_CHECK_EQUAL( differ, 0 );
    BOOST_CHECK_EQUAL( differChild, 0 );
}


/// BuildsArePure's other process: with BRAID_QA_PURE_CHILD naming a file, the digests into it.
BOOST_AUTO_TEST_CASE( PureBuildsChild )
{
    const char* file = std::getenv( "BRAID_QA_PURE_CHILD" );

    if( !file )
        return;

    std::vector<int> order;

    for( int i = 0; i < PURE_SPINES; i++ )
        order.push_back( i );

    std::ofstream out( file );

    for( const std::string& digest : pureDigests( *this, order, true, true ) )
        out << digest << "\n";
}


/**
 * What a rebuild costs (problem 5 of the robustness round): band A's first 120 stress spines,
 * each built once as the stress test builds them, must average no more than the staircase fans
 * did before the curved ones came (33 ms), and none take a frame of 100 ms or more.  The
 * slowest three are built twice more and judged on their best (the machine is shared: a spike
 * of its own is not the bundle's).  Before: 70 ms mean, the worst over a second (fan walks of
 * 70 ms and more, each up to three per fan).
 */
BOOST_AUTO_TEST_CASE( BandARebuildBudget )
{
    using CLOCK = std::chrono::steady_clock;

    setUp();

    PNS::BRAID_PLACER*          placer = begin( wxT( "J1" ), wxT( "J2" ) );
    const std::vector<VECTOR2I> holes = throughCopper();
    RNG                         rng( 20261109u + 'A' );
    const int                   SPINES = 120;

    std::vector<std::pair<double, std::vector<VECTOR2I>>> timed;
    double                                                total = 0.0;

    // BRAID_PROFILE=1: the builds' time per phase, printed at the end
    const bool profile = std::getenv( "BRAID_PROFILE" ) != nullptr;

    PNS::BRAID_BUNDLE::ResetProfile();
    PNS::BRAID_BUNDLE::SetProfiling( profile );

    for( int i = 0; i < SPINES; i++ )
    {
        const std::vector<VECTOR2I> spine = stressSpine( rng, i, m_spineStart, m_spineEnd, holes );
        CLOCK::time_point           t0 = CLOCK::now();

        BOOST_REQUIRE( placer->SetSpine( spine ) );

        const double ms = std::chrono::duration<double, std::milli>( CLOCK::now() - t0 ).count();
        total += ms;
        timed.emplace_back( ms, spine );
    }

    if( profile )
    {
        BOOST_TEST_MESSAGE( PNS::BRAID_BUNDLE::ProfileText() );
        PNS::BRAID_BUNDLE::SetProfiling( false );
    }

    std::sort( timed.begin(), timed.end(),
               []( const auto& aA, const auto& aB ) { return aA.first > aB.first; } );

    double worst = 0.0;

    for( size_t k = 0; k < 3 && k < timed.size(); k++ )
    {
        double best = timed[k].first;

        for( int again = 0; again < 2; again++ )
        {
            BOOST_REQUIRE( placer->SetSpine( { m_spineStart, m_spineEnd } ) );

            CLOCK::time_point t0 = CLOCK::now();
            BOOST_REQUIRE( placer->SetSpine( timed[k].second ) );
            best = std::min( best, std::chrono::duration<double, std::milli>( CLOCK::now() - t0 ).count() );
        }

        worst = std::max( worst, best );
    }

    BOOST_TEST_MESSAGE( "band A rebuilds: " << total / SPINES << " ms mean over " << SPINES
                        << " spines, the slowest " << worst << " ms" );
    BOOST_CHECK_LE( total / SPINES, 33.0 );
    BOOST_CHECK_LT( worst, 100.0 );

    m_router.AbortPlacement();
    m_router.StopRouting();
}


/**
 * Arcs (BRAID_FAN_PARAMS::m_arcs): bands on the three test boards, straight and bent, each built
 * with the copper as chords (arcs off) and as arcs and lines (on).  Reports the pieces per lane
 * both ways (the body's and the fans' apart) and how far the copper moved.  With arcs, on every
 * band:
 *   - fewer pieces than chords;
 *   - every vertex of the chords within the chord error of the arcs standing for them, and every
 *     point of the arcs within twice that of the chords (an arc bows past its chords by up to
 *     the chord error, and a fitted one strays up to that much more);
 *   - joints exact: each piece ends where the next starts, a via where its tracks meet;
 *   - no arc tighter than the bundle's lanes turn (the innermost lane's radius: the corner
 *     radius less the half width) or than the fans bend (BRAID_FAN::MinRadius());
 *   - no spacing between the bundle's own nets closer than the rule (judge()), and no more
 *     collisions with the board than the chords had.
 * With BRAID_QA_SVG_DIR set, per band a picture with the strokes in alternating colours
 * (<case>_<band>_strokes), a close look at a corner and a fan, and the chords over the arcs
 * (<case>_<band>_chords).
 */
BOOST_AUTO_TEST_CASE( ArcsAgainstChords )
{
    struct ARC_BAND
    {
        const char*                                          m_name;
        wxString                                             m_board;
        const char*                                          m_from;
        const char*                                          m_to;
        std::vector<VECTOR2D>                                m_inner;   ///< mm, between the ends
        std::optional<std::pair<PCB_LAYER_ID, PCB_LAYER_ID>> m_pair;
    };

    const std::vector<ARC_BAND> bands = {
        { "A", wxT( "braid_test/braid_test" ), "J1", "J2", {}, std::nullopt },
        { "A_bent", wxT( "braid_test/braid_test" ), "J1", "J2",
          { VECTOR2D( 86, 60 ), VECTOR2D( 106, 65 ) }, std::nullopt },
        { "A_s_bend", wxT( "braid_test/braid_test" ), "J1", "J2",
          { VECTOR2D( 68, 60.89 ), VECTOR2D( 78, 54 ), VECTOR2D( 92, 52 ), VECTOR2D( 104, 60 ),
            VECTOR2D( 118, 70 ), VECTOR2D( 132, 66 ) },
          std::nullopt },
        { "B", wxT( "braid_test/braid_test" ), "J3", "J4", {}, std::nullopt },
        { "C", wxT( "braid_test/braid_test" ), "J5", "J6", {}, std::nullopt },
        { "4L_A", wxT( "braid_test4/braid_test4" ), "J1", "J2", {},
          std::make_pair( F_Cu, In2_Cu ) },
        { "peel_P", wxT( "braid_peel/braid_peel" ), "J1", "J2", {}, std::nullopt },
    };

    for( const ARC_BAND& band : bands )
    {
        BOOST_TEST_CONTEXT( "band " << band.m_name )
        {
            m_pair = band.m_pair;
            setUp( band.m_board );

            PNS::BRAID_PLACER*    placer = begin( wxString( band.m_from ), wxString( band.m_to ) );
            std::vector<VECTOR2I> spine = { m_spineStart };

            for( const VECTOR2D& p : band.m_inner )
                spine.push_back( at( p.x, p.y ) );

            spine.push_back( m_spineEnd );

            struct COUNT
            {
                int    m_body = 0;
                int    m_fans = 0;
                int    m_arcs = 0;
                int    m_nets = 0;
                double PerLane() const { return m_nets ? ( m_body + m_fans ) / (double) m_nets : 0.0; }
            };

            auto count =
                    []( const PNS::BRAID_BUNDLE& aBundle )
                    {
                        COUNT c;
                        c.m_nets = (int) aBundle.Runs().size();

                        for( const PNS::BRAID_BUNDLE::RUN& run : aBundle.Runs() )
                        {
                            for( const PNS::BRAID_BUNDLE::PIECE& piece : run.m_pieces )
                            {
                                if( piece.m_kind != PNS::BRAID_BUNDLE::PIECE_KIND::TRACK )
                                    continue;

                                ( piece.m_fan ? c.m_fans : c.m_body ) += piece.m_line.ShapeCount();
                                c.m_arcs += (int) piece.m_line.ArcCount();
                            }
                        }

                        return c;
                    };

            // Chords
            placer->SetArcs( false );
            BOOST_REQUIRE( placer->SetSpine( spine ) );
            BOOST_REQUIRE( placer->Bundle() );

            const COUNT   off = count( *placer->Bundle() );
            const VERDICT offVerdict = judge( placer );
            const int     offCollisions = placer->Collisions();

            std::map<int, std::vector<SHAPE_LINE_CHAIN>> offBody;

            for( const PNS::BRAID_BUNDLE::RUN& run : placer->Bundle()->Runs() )
            {
                for( const PNS::BRAID_BUNDLE::PIECE& piece : run.m_pieces )
                {
                    if( piece.m_kind == PNS::BRAID_BUNDLE::PIECE_KIND::TRACK && !piece.m_fan )
                        offBody[run.m_net].push_back( piece.m_line );
                }
            }

            if( BRAID_QA::SVG::Enabled() )
                picture( placer, caseName() + "_" + band.m_name + "_off", spine, "arcs off" );

            // Arcs
            placer->SetArcs( true );
            BOOST_REQUIRE( placer->SetSpine( spine ) );
            BOOST_REQUIRE( placer->Bundle() );

            const PNS::BRAID_BUNDLE& bundle = *placer->Bundle();
            const COUNT              on = count( bundle );
            const VERDICT            onVerdict = judge( placer );
            const double             tolerance = placer->FanParams().m_chordError;
            const double least = std::min( bundle.CornerRadius() - bundle.HalfWidth(),
                                           (double) placer->FanMinRadius() );

            // Where lanes move (ramps, stage windows): their arcs are fitted to the curve, as
            // tight as it bends there
            auto moving =
                    [&]( double aS )
                    {
                        for( const PNS::BRAID_BUNDLE::WINDOW& w : bundle.Windows() )
                        {
                            if( aS >= w.m_s0 && aS <= w.m_s1 )
                                return true;
                        }

                        for( const PNS::BRAID_BUNDLE::SPREAD& z : bundle.Spreads() )
                        {
                            if( ( aS >= z.m_in && aS <= z.m_s0 ) || ( aS >= z.m_s1 && aS <= z.m_out ) )
                                return true;
                        }

                        return false;
                    };

            double worstLane = 0.0;      // a body arc's point off its lane (the true curve)
            double worstVertex = 0.0;    // a chord's vertex off the arcs
            double worstArc = 0.0;       // an arc's point off the chords
            double tightest = std::numeric_limits<double>::max();
            double moved = 0.0;          // the body's copper from where the chords were
            int    joints = 0;
            int    tight = 0;

            for( const PNS::BRAID_BUNDLE::RUN& run : bundle.Runs() )
            {
                size_t body = 0;

                for( size_t i = 0; i < run.m_pieces.size(); i++ )
                {
                    const PNS::BRAID_BUNDLE::PIECE& piece = run.m_pieces[i];

                    if( i > 0 )
                    {
                        const PNS::BRAID_BUNDLE::PIECE& prev = run.m_pieces[i - 1];
                        const VECTOR2I end = prev.m_kind == PNS::BRAID_BUNDLE::PIECE_KIND::VIA
                                                     ? prev.m_pos
                                                     : prev.m_line.CLastPoint();
                        const VECTOR2I start = piece.m_kind == PNS::BRAID_BUNDLE::PIECE_KIND::VIA
                                                       ? piece.m_pos
                                                       : piece.m_line.CPoint( 0 );

                        joints += end != start ? 1 : 0;
                    }

                    if( piece.m_kind != PNS::BRAID_BUNDLE::PIECE_KIND::TRACK )
                        continue;

                    BOOST_REQUIRE( piece.m_chords.PointCount() >= 2 );
                    BOOST_CHECK( piece.m_chords.CPoint( 0 ) == piece.m_line.CPoint( 0 ) );
                    BOOST_CHECK( piece.m_chords.CLastPoint() == piece.m_line.CLastPoint() );

                    for( int k = 0; k < piece.m_chords.PointCount(); k++ )
                    {
                        worstVertex = std::max( worstVertex,
                                                PNS::BRAID_ARCS::Distance( piece.m_line,
                                                                           piece.m_chords.CPoint( k ) ) );
                    }

                    const std::vector<VECTOR2I> samples = [&]()
                    {
                        std::vector<VECTOR2I> out;

                        for( const SHAPE_ARC& arc : piece.m_line.CArcs() )
                        {
                            const SHAPE_LINE_CHAIN poly = arc.ConvertToPolyline( 100 );

                            for( int k = 0; k < poly.PointCount(); k++ )
                                out.push_back( poly.CPoint( k ) );

                            const double s = bundle.ArclengthAt( arc.GetArcMid() );

                            // The body's corners: concentric, the innermost lane a pitch of
                            // radius at least; the fans no tighter than they bend
                            if( piece.m_fan || !moving( s ) )
                            {
                                tightest = std::min( tightest, arc.GetRadius() );

                                if( arc.GetRadius() < 0.98 * least )
                                    tight++;
                            }
                        }

                        return out;
                    }();

                    for( const VECTOR2I& q : samples )
                        worstArc = std::max( worstArc, PNS::BRAID_ARCS::Distance( piece.m_chords, q ) );

                    // A body arc against its lane: the lane's points every 2 um around it
                    if( !piece.m_fan )
                    {
                        for( const VECTOR2I& q : samples )
                        {
                            const double     s = bundle.ArclengthAt( q );
                            SHAPE_LINE_CHAIN lane;

                            for( int k = -40; k <= 40; k++ )
                            {
                                const double at = std::clamp( s + 2000.0 * k, 0.0, bundle.Length() );
                                lane.Append( bundle.LanePoint( run.m_net, at ) );
                            }

                            worstLane = std::max( worstLane, PNS::BRAID_ARCS::Distance( lane, q ) );
                        }
                    }

                    // How far the body moved from its chords as they were with arcs off
                    if( !piece.m_fan && offBody.count( run.m_net )
                        && body < offBody[run.m_net].size() )
                    {
                        const SHAPE_LINE_CHAIN& was = offBody[run.m_net][body];

                        for( const VECTOR2I& q : samples )
                            moved = std::max( moved, PNS::BRAID_ARCS::Distance( was, q ) );

                        body++;
                    }
                }
            }

            if( std::getenv( "BRAID_QA_ARCS_DUMP" ) )
            {
                const PNS::BRAID_BUNDLE::RUN& run = bundle.Runs()[std::atoi( std::getenv( "BRAID_QA_ARCS_DUMP" ) )];

                for( const PNS::BRAID_BUNDLE::PIECE& piece : run.m_pieces )
                {
                    if( piece.m_kind != PNS::BRAID_BUNDLE::PIECE_KIND::TRACK )
                        continue;

                    std::ostringstream d;
                    d << ( piece.m_fan ? "fan" : "body" ) << " " << piece.m_line.ShapeCount()
                      << " pieces, " << piece.m_chords.PointCount() << " chord points:";

                    for( const BRAID_QA::STROKE& st : BRAID_QA::OrderedStrokes( piece.m_line ) )
                    {
                        d << "\n   " << ( st.m_isArc ? "arc " : "seg " ) << st.m_seg.A << " "
                          << st.m_seg.B << " len " << st.m_seg.Length();

                        if( st.m_isArc )
                            d << " r " << st.m_arc.GetRadius();
                    }

                    BOOST_TEST_MESSAGE( d.str() );
                }
            }

            std::ostringstream msg;
            msg << "arcs, band " << band.m_name << " (" << band.m_board << ", " << on.m_nets
                << " nets): pieces per lane " << off.PerLane() << " as chords, " << on.PerLane()
                << " as arcs (body " << off.m_body / (double) std::max( 1, off.m_nets ) << " -> "
                << on.m_body / (double) std::max( 1, on.m_nets ) << ", fans "
                << off.m_fans / (double) std::max( 1, off.m_nets ) << " -> "
                << on.m_fans / (double) std::max( 1, on.m_nets ) << "), " << on.m_arcs
                << " arcs; worst chord vertex off the arcs " << worstVertex / 1000.0
                << " um, worst arc point off the chords " << worstArc / 1000.0
                << " um, worst body arc point off its lane " << worstLane / 1000.0
                << " um, tightest arc " << tightest / 1e6 << " mm (least " << least / 1e6
                << " mm), body moved at most " << moved / 1000.0 << " um; collisions "
                << offCollisions << " -> " << placer->Collisions();

            BOOST_TEST_MESSAGE( msg.str() );

            BOOST_CHECK_LT( on.m_body + on.m_fans, off.m_body + off.m_fans );
            BOOST_CHECK_GT( on.m_arcs, 0 );
            BOOST_CHECK_LE( worstVertex, tolerance + 200.0 );
            BOOST_CHECK_LE( worstArc, 3.0 * tolerance );
            BOOST_CHECK_LE( worstLane, tolerance + 2.0 );
            BOOST_CHECK_EQUAL( joints, 0 );
            BOOST_CHECK_EQUAL( tight, 0 );
            BOOST_CHECK_MESSAGE( onVerdict.m_selfViolations == 0 && onVerdict.m_fanHits == 0,
                                 onVerdict.m_why );
            BOOST_CHECK_LE( placer->Collisions(), offCollisions );
            BOOST_CHECK_LE( onVerdict.m_boardHits, offVerdict.m_boardHits );

            if( BRAID_QA::SVG::Enabled() )
            {
                picture( placer, caseName() + "_" + band.m_name + "_on", spine, "arcs on" );

                const int width = m_router.Sizes().TrackWidth();

                // The strokes, alternate ones coloured apart
                {
                    BRAID_QA::SVG svg( caseName() + "_" + band.m_name + "_strokes" );
                    BOX2I         area( bundle.RoundedSpine().front() );

                    for( const PNS::BRAID_BUNDLE::RUN& run : bundle.Runs() )
                    {
                        area.Merge( run.m_startPad );
                        area.Merge( run.m_endPad );
                    }

                    area.Inflate( pcbIUScale.mmToIU( 2 ) );
                    BRAID_QA::DrawBoardCopper( svg, m_board.get(), area );
                    BRAID_QA::DrawStrokes( svg, bundle, width );
                    svg.Caption( msg.str() );
                    svg.Caption( "arcs orange and purple, straight segments black and grey, "
                                 "alternately; a green dot where each piece starts" );
                    BOOST_CHECK( svg.Write() );
                }

                // A close look: the first corner of the spine (or its middle) and the end fan
                for( int look = 0; look < 2; look++ )
                {
                    VECTOR2I centre = look == 0 ? bundle.PointAt( bundle.Length() / 2.0 )
                                                : bundle.RoundedSpine().back();

                    if( look == 0 )
                    {
                        for( size_t j = 1; j + 1 < bundle.RoundedSpine().size(); j++ )
                        {
                            const VECTOR2I a = bundle.RoundedSpine()[j - 1];
                            const VECTOR2I b = bundle.RoundedSpine()[j];
                            const VECTOR2I c = bundle.RoundedSpine()[j + 1];

                            if( ( b - a ).EuclideanNorm() < pcbIUScale.mmToIU( 0.5 )
                                && ( c - b ).EuclideanNorm() < pcbIUScale.mmToIU( 0.5 ) )
                            {
                                centre = b;
                                break;
                            }
                        }
                    }

                    BRAID_QA::SVG svg( caseName() + "_" + band.m_name
                                       + ( look == 0 ? "_strokes_corner" : "_strokes_fan" ) );
                    const int     half = pcbIUScale.mmToIU( look == 0 ? 2.5 : 4.0 );
                    const BOX2I   frame( centre - VECTOR2I( half, half ), VECTOR2I( 2 * half, 2 * half ) );

                    BRAID_QA::DrawBoardCopper( svg, m_board.get(), frame );
                    BRAID_QA::DrawStrokes( svg, bundle, width, frame );
                    svg.Frame( frame );
                    svg.Caption( std::string( "close look at " )
                                 + ( look == 0 ? "a corner" : "the end fan" ) + ", band "
                                 + band.m_name );
                    svg.Caption( "arcs orange and purple, straight segments black and grey, "
                                 "alternately; a green dot where each piece starts" );
                    BOOST_CHECK( svg.Write( 0.2 ) );
                }

                // The chords as they were (arcs off, thin black) over the arcs (wide, light)
                {
                    BRAID_QA::SVG svg( caseName() + "_" + band.m_name + "_chords" );
                    VECTOR2I      centre = bundle.PointAt( bundle.Length() / 2.0 );

                    for( size_t j = 1; j + 1 < bundle.RoundedSpine().size(); j++ )
                    {
                        const VECTOR2I a = bundle.RoundedSpine()[j - 1];
                        const VECTOR2I b = bundle.RoundedSpine()[j];
                        const VECTOR2I c = bundle.RoundedSpine()[j + 1];

                        if( ( b - a ).EuclideanNorm() < pcbIUScale.mmToIU( 0.5 )
                            && ( c - b ).EuclideanNorm() < pcbIUScale.mmToIU( 0.5 ) )
                        {
                            centre = b;
                            break;
                        }
                    }

                    const int   half = pcbIUScale.mmToIU( 1.5 );
                    const BOX2I frame( centre - VECTOR2I( half, half ), VECTOR2I( 2 * half, 2 * half ) );

                    BRAID_QA::DrawStrokes( svg, bundle, width, frame );

                    for( const auto& [net, lines] : offBody )
                    {
                        for( const SHAPE_LINE_CHAIN& line : lines )
                            svg.Chain( line, width / 10, "#000000", 1.0 );
                    }

                    svg.Frame( frame );
                    svg.Caption( "the body's chords with arcs off (thin black) over its arcs "
                                 "(wide, alternating colours), band " + std::string( band.m_name )
                                 + "; the copper moved at most "
                                 + std::to_string( moved / 1000.0 ) + " um" );
                    BOOST_CHECK( svg.Write( 0.2 ) );
                }
            }

            m_router.AbortPlacement();
            m_router.StopRouting();
        }
    }

    m_pair.reset();
}


BOOST_AUTO_TEST_SUITE_END()

