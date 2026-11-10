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

#include <router/pns_braid_arcs.h>
#include <router/pns_braid_bundle.h>
#include <router/pns_braid_fan.h>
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
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <vector>


/**
 * Braid router, milestone 3: the static bundle, and milestone 4's first half: obstacles.
 *
 * The builder cases check what the milestone is for: every net's run is connected from its
 * start pad to its end pad with a via at every layer change, the vias are the plan's (plus the
 * underpasses'), and no two nets on the same layer come closer than track width plus clearance
 * anywhere along the bundle, fans included (milestone 8), nor closer to another net's pad than
 * half a width plus clearance; the body keeps off every pad.  With obstacles, no track lies in a span blocked on its layer, no via in a
 * blocked or via-blocked spot, and every piece keeps its clearance from the obstacle copper.
 *
 * With BRAID_QA_SVG_DIR set, every case writes a picture of itself there.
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
    int              m_net;
    int              m_layer;
    SEG              m_seg;     ///< An arc's chord.
    bool             m_fan = false;
    BRAID_QA::STROKE m_stroke;  ///< The copper: the segment, or the arc.
};


/// A run's body pieces: the fans left out.
std::vector<BUNDLE::PIECE> bodyPieces( const BUNDLE::RUN& aRun )
{
    std::vector<BUNDLE::PIECE> out;

    for( const BUNDLE::PIECE& piece : aRun.m_pieces )
    {
        if( !piece.m_fan )
            out.push_back( piece );
    }

    return out;
}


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
                  const std::vector<BUNDLE::PAD_END>& aEnds, const BUNDLE::PARAMS& aParams,
                  int aExpectedVias = -1 )
{
    BOOST_REQUIRE( aBundle.IsValid() );
    BOOST_REQUIRE( aBundle.Plan() );
    BOOST_CHECK_MESSAGE( aBundle.Fits(), "the bundle had to give way" );

    for( const BUNDLE::PROBLEM& problem : aBundle.Problems() )
    {
        BOOST_TEST_MESSAGE( "problem: " << BUNDLE::ProblemName( problem.m_kind ) << " at "
                                        << problem.m_s0 << " .. " << problem.m_s1 );
    }

    const PNS::BRAID_PLAN& plan = *aBundle.Plan();

    BOOST_CHECK_EQUAL( aBundle.ViaCount(), aExpectedVias < 0 ? plan.ViaCount() : aExpectedVias );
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

            // Track, via, track, ...: a via between tracks on different layers, and a fan track
            // and the body's track on one layer following each other where they meet.  From the
            // start pad to the end pad, unless a fan left the net out (then from or to its
            // lane's end); on the front layer at both ends, unless the net stays down to its
            // end pad.
            const bool down = run.m_endFan == BUNDLE::FAN_HOW::DOWN;

            const BUNDLE::PAD_END* endPad = nullptr;

            for( const BUNDLE::PAD_END& pad : aEnds )
            {
                if( pad.m_net == run.m_net )
                    endPad = &pad;
            }

            BOOST_REQUIRE( endPad );
            BOOST_REQUIRE( pieces.front().m_kind == BUNDLE::PIECE_KIND::TRACK );
            BOOST_REQUIRE( pieces.back().m_kind == BUNDLE::PIECE_KIND::TRACK );
            BOOST_CHECK_EQUAL( pieces.front().m_layer, FRONT );

            if( run.m_endFan == BUNDLE::FAN_HOW::NONE )
                BOOST_CHECK_EQUAL( pieces.back().m_layer, run.m_bodyEndsDown ? BACK : FRONT );
            else
                BOOST_CHECK( pieces.back().m_layer == FRONT  ? endPad->m_onFront
                             : pieces.back().m_layer == BACK ? endPad->m_onBack
                                                             : pieces.back().m_layer
                                                                       == endPad->m_ownLayer );

            BOOST_CHECK( !down || pieces.back().m_layer == BACK );
            BOOST_CHECK( pieces.front().m_line.CPoint( 0 )
                         == ( run.m_startFan == BUNDLE::FAN_HOW::NONE ? run.m_bodyStart
                                                                       : run.m_startPad ) );
            BOOST_CHECK( pieces.back().m_line.CLastPoint()
                         == ( run.m_endFan == BUNDLE::FAN_HOW::NONE ? run.m_bodyEnd
                                                                     : run.m_endPad ) );

            int vianum = 0;

            for( size_t i = 0; i < pieces.size(); i++ )
            {
                const BUNDLE::PIECE& piece = pieces[i];

                if( piece.m_kind == BUNDLE::PIECE_KIND::VIA )
                {
                    // A via joins the tracks either side of it, and they change layer there
                    BOOST_REQUIRE( i > 0 && i + 1 < pieces.size() );
                    BOOST_REQUIRE( pieces[i - 1].m_kind == BUNDLE::PIECE_KIND::TRACK );
                    BOOST_REQUIRE( pieces[i + 1].m_kind == BUNDLE::PIECE_KIND::TRACK );
                    BOOST_CHECK( pieces[i - 1].m_line.CLastPoint() == piece.m_pos );
                    BOOST_CHECK( pieces[i + 1].m_line.CPoint( 0 ) == piece.m_pos );
                    BOOST_CHECK_NE( pieces[i - 1].m_layer, pieces[i + 1].m_layer );
                    vias.push_back( { run.m_net, piece.m_pos } );

                    if( !piece.m_fan )
                        vianum++;

                    continue;
                }

                BOOST_REQUIRE( piece.m_layer == FRONT || piece.m_layer == BACK
                               || ( piece.m_fan && piece.m_layer == endPad->m_ownLayer ) );
                BOOST_REQUIRE_GE( piece.m_line.PointCount(), 2 );

                if( i > 0 && pieces[i - 1].m_kind == BUNDLE::PIECE_KIND::TRACK )
                {
                    BOOST_CHECK( pieces[i - 1].m_fan != piece.m_fan );
                    BOOST_CHECK_EQUAL( pieces[i - 1].m_layer, piece.m_layer );
                    BOOST_CHECK( pieces[i - 1].m_line.CLastPoint() == piece.m_line.CPoint( 0 ) );
                }

                const SHAPE_LINE_CHAIN& line = piece.m_line;

                // Every segment and arc counts, the fans' too
                for( const BRAID_QA::STROKE& stroke : BRAID_QA::Strokes( line ) )
                {
                    BOOST_CHECK( stroke.m_seg.A != stroke.m_seg.B );
                    segs.push_back( { run.m_net, piece.m_layer, stroke.m_seg, piece.m_fan, stroke } );
                }

                // No collinear points left behind (between straight segments)
                for( int k = 1; k + 1 < line.PointCount(); k++ )
                {
                    BOOST_CHECK_MESSAGE( !BRAID_QA::RedundantVertex( line, k ),
                                         ( piece.m_fan ? "fan" : "body" ) << " vertex " << k << " of "
                                         << line.PointCount() << " in line: " << line.CPoint( k - 1 )
                                         << " " << line.CPoint( k ) << " " << line.CPoint( k + 1 ) );

                    if( BRAID_QA::RedundantVertex( line, k ) && getenv( "DBG" ) )
                    {
                        std::ostringstream d;
                        for( int q = 0; q < line.PointCount(); q++ )
                            d << q << ":" << line.CPoint( q ) << ( line.IsPtOnArc( q ) ? "a" : "" ) << " ";
                        for( const SHAPE_ARC& a : line.CArcs() )
                            d << "\n arc " << a.GetP0() << a.GetArcMid() << a.GetP1() << " r " << a.GetRadius();
                        BOOST_TEST_MESSAGE( d.str() );
                        break;
                    }
                }
            }

            // Two body vias per back-layer stretch, one fewer staying down to the end pad (or
            // leaving along the way from a back stretch); with no underpass that is the plan's
            // stage
            const bool endsDown = down || run.m_bodyEndsDown;

            BOOST_CHECK_EQUAL( vianum, 2 * (int) run.m_backSpans.size() - ( endsDown ? 1 : 0 ) );

            if( aBundle.Underpasses().empty() )
                BOOST_CHECK_EQUAL( vianum, plan.Dives( run.m_net ) ? 2 - ( endsDown ? 1 : 0 ) : 0 );
        }
    }

    // Pads: every track keeps a clearance off the other nets' pads on its layer, every via off
    // every other net's pad; the body keeps off every pad, its own nets' included (it stops
    // short of them and the fans reach them)
    const double padTrackGap = aParams.m_trackWidth / 2.0 + aParams.m_clearance;
    const double padViaGap = aParams.m_viaDiameter / 2.0 + aParams.m_clearance;
    int          padViolations = 0;

    for( const std::vector<BUNDLE::PAD_END>* list : { &aStarts, &aEnds } )
    {
        for( const BUNDLE::PAD_END& pad : *list )
        {
            for( const LAID_SEG& seg : segs )
            {
                const bool on = ( seg.m_layer == FRONT && pad.m_onFront )
                                || ( seg.m_layer == BACK && pad.m_onBack )
                                || ( pad.m_ownLayer >= 0 && seg.m_layer == pad.m_ownLayer );
                const bool counts = on && ( seg.m_net != pad.m_net || !seg.m_fan );
                const double d = BRAID_QA::PadDistance( pad, seg.m_stroke );

                if( counts && d < padTrackGap && padViolations++ < 5 )
                {
                    BOOST_ERROR( ( seg.m_fan ? "fan" : "body" ) << " segment of net " << seg.m_net
                                 << " " << seg.m_seg << " is " << d << " from the pad of net "
                                 << pad.m_net << " at " << pad.m_pos << ", need " << padTrackGap );
                }
            }

            for( const LAID_VIA& via : vias )
            {
                const double d = PNS::BRAID_FAN::PadDistance( pad, SEG( via.m_pos, via.m_pos ) );

                if( via.m_net != pad.m_net && d < padViaGap && padViolations++ < 5 )
                {
                    BOOST_ERROR( "via of net " << via.m_net << " at " << via.m_pos << " is " << d
                                 << " from the pad of net " << pad.m_net );
                }
            }
        }
    }

    BOOST_CHECK_EQUAL( padViolations, 0 );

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

            int d = KiROUND( BRAID_QA::Distance( segs[i].m_stroke, segs[j].m_stroke ) );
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
            if( seg.m_net != via.m_net
                && BRAID_QA::Distance( seg.m_stroke, via.m_pos ) < viaTrackGap )
            {
                if( viaViolations++ < 5 )
                {
                    BOOST_ERROR( "via of net " << via.m_net << " at " << via.m_pos << " is "
                                               << BRAID_QA::Distance( seg.m_stroke, via.m_pos )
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

            // Holes keep the board's hole to hole gap, whatever their nets
            const double holeGap = aParams.m_viaDrill + aParams.m_holeClearance;

            if( aParams.m_holeClearance > 0 && other.m_pos != via.m_pos
                && ( other.m_pos - via.m_pos ).EuclideanNorm() < holeGap )
            {
                if( viaViolations++ < 5 )
                    BOOST_ERROR( "holes of nets " << via.m_net << " and " << other.m_net
                                                  << " at " << via.m_pos << " closer than "
                                                  << holeGap );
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


/**
 * Synthetic copper for the pure builder: tracks on one layer, through holes (a pad or via,
 * both layers) and via keepouts.  It answers the bundle's probes the way the placer's world
 * would, by plain distances, and checks the result by the same distances.
 */
struct OBSTACLES
{
    struct TRACK
    {
        SEG m_seg;
        int m_width;
        int m_layer;
    };

    struct ROUND
    {
        VECTOR2I m_pos;
        int      m_diameter;
    };

    std::vector<TRACK> m_tracks;
    std::vector<ROUND> m_holes;     ///< Copper on both layers.
    std::vector<ROUND> m_noVia;     ///< No via centre inside (diameter = keepout).
    BUNDLE::PARAMS     m_params = params();

    bool TrackBlocked( const SEG& aSeg, int aLayer ) const
    {
        const int half = m_params.m_trackWidth / 2 + m_params.m_clearance;

        for( const TRACK& t : m_tracks )
        {
            if( t.m_layer == aLayer && aSeg.Distance( t.m_seg ) < t.m_width / 2 + half )
                return true;
        }

        for( const ROUND& h : m_holes )
        {
            if( aSeg.Distance( h.m_pos ) < h.m_diameter / 2 + half )
                return true;
        }

        return false;
    }

    bool ViaBlocked( const VECTOR2I& aPos ) const
    {
        const int half = m_params.m_viaDiameter / 2 + m_params.m_clearance;

        for( const TRACK& t : m_tracks )
        {
            if( t.m_seg.Distance( aPos ) < t.m_width / 2 + half )
                return true;
        }

        for( const ROUND& h : m_holes )
        {
            if( ( h.m_pos - aPos ).EuclideanNorm() < h.m_diameter / 2 + half )
                return true;
        }

        for( const ROUND& k : m_noVia )
        {
            if( ( k.m_pos - aPos ).EuclideanNorm() < k.m_diameter / 2 )
                return true;
        }

        return false;
    }

    BUNDLE::PARAMS Params() const
    {
        BUNDLE::PARAMS p = m_params;

        p.m_trackBlocked = [this]( const SEG& aSeg, int aLayer, int aNet )
                           {
                               return TrackBlocked( aSeg, aLayer );
                           };

        p.m_viaBlocked = [this]( const VECTOR2I& aPos, int aNet )
                         {
                             return ViaBlocked( aPos );
                         };

        return p;
    }

    void Draw( BRAID_QA::SVG& aSvg ) const
    {
        for( const TRACK& t : m_tracks )
        {
            aSvg.Track( t.m_seg, t.m_width,
                        t.m_layer == FRONT ? BRAID_QA::OBSTACLE_FRONT : BRAID_QA::OBSTACLE_BACK,
                        1.0 );
        }

        for( const ROUND& h : m_holes )
            aSvg.Circle( h.m_pos, h.m_diameter, BRAID_QA::OBSTACLE_FRONT, 1.0 );

        for( const ROUND& k : m_noVia )
            aSvg.Circle( k.m_pos, k.m_diameter, "none", 1.0, "#000000", mm( 0.03 ) );
    }
};


/// The case's picture, when BRAID_QA_SVG_DIR is set; aSuffix tells apart several of one case.
void picture( const BUNDLE& aBundle, const OBSTACLES* aObstacles = nullptr,
              const std::string& aSuffix = "" )
{
    if( !BRAID_QA::SVG::Enabled() )
        return;

    std::string name = "PnsBraidBundle_"
                       + boost::unit_test::framework::current_test_case().p_name.get() + aSuffix;
    BRAID_QA::SVG svg( name );

    if( aObstacles )
        aObstacles->Draw( svg );

    const BUNDLE::PARAMS p = params();
    BRAID_QA::DrawBundle( svg, aBundle, FRONT, BACK, p.m_trackWidth, p.m_viaDiameter,
                          p.m_viaDrill, mm( 0.6 ) );

    BOOST_CHECK( svg.Write() );
}


/**
 * The obstacle promises: no track piece on a layer lies in a span blocked on that layer, no
 * via in a blocked span or on a via-blocked spot, and every piece clear of the obstacle copper
 * by the clearance, fans included.
 */
void checkObstacles( const BUNDLE& aBundle, const OBSTACLES& aObstacles )
{
    const BUNDLE::PARAMS& p = aObstacles.m_params;
    int                   problems = 0;

    auto inside =
            []( const std::vector<BUNDLE::SPAN>& aSpans, double aA, double aB )
            {
                // Open overlap: touching a blocked span's end is not lying in it
                for( const BUNDLE::SPAN& span : aSpans )
                {
                    if( aA < span.m_s1 && aB > span.m_s0 )
                        return true;
                }

                return false;
            };

    auto at =
            []( const std::vector<BUNDLE::SPAN>& aSpans, double aS )
            {
                for( const BUNDLE::SPAN& span : aSpans )
                {
                    if( aS >= span.m_s0 && aS <= span.m_s1 )
                        return true;
                }

                return false;
            };

    for( const BUNDLE::RUN& run : aBundle.Runs() )
    {
        BOOST_TEST_CONTEXT( "net " << run.m_net )
        {
            // In arclength: the back stretches, and the front ones between them
            double cursor = 0.0;

            for( const BUNDLE::SPAN& back : run.m_backSpans )
            {
                BOOST_CHECK_MESSAGE( !inside( aBundle.Blocked( FRONT ), cursor, back.m_s0 ),
                                     "front stretch " << cursor << " .. " << back.m_s0
                                                      << " runs through blocked front copper" );
                BOOST_CHECK_MESSAGE( !inside( aBundle.Blocked( BACK ), back.m_s0, back.m_s1 ),
                                     "back stretch " << back.m_s0 << " .. " << back.m_s1
                                                     << " runs through blocked back copper" );

                for( double s : { back.m_s0, back.m_s1 } )
                {
                    BOOST_CHECK_MESSAGE( !at( aBundle.Blocked( FRONT ), s )
                                                 && !at( aBundle.Blocked( BACK ), s ),
                                         "via at s " << s << " in a blocked span" );
                }

                cursor = back.m_s1;
            }

            BOOST_CHECK_MESSAGE( !inside( aBundle.Blocked( FRONT ), cursor,
                                          std::min( aBundle.Length(), run.m_bodyEndS > 0.0
                                                                              ? run.m_bodyEndS
                                                                              : aBundle.Length() ) ),
                                 "front stretch " << cursor << " .. end runs through blocked "
                                                  "front copper" );

            // And in the plane, by distance
            for( size_t i = 0; i < run.m_pieces.size(); i++ )
            {
                const BUNDLE::PIECE& piece = run.m_pieces[i];

                if( piece.m_kind == BUNDLE::PIECE_KIND::VIA )
                {
                    if( aObstacles.ViaBlocked( piece.m_pos ) && problems++ < 5 )
                        BOOST_ERROR( "via at " << piece.m_pos << " on a blocked spot" );

                    continue;
                }

                // Every segment, the fans' too, an arc by chords within 50 nm of it
                for( const SEG& seg : PNS::BRAID_ARCS::Segments( piece.m_line, 50 ) )
                {
                    if( aObstacles.TrackBlocked( seg, piece.m_layer ) && problems++ < 5 )
                    {
                        BOOST_ERROR( "track " << seg << " on layer " << piece.m_layer
                                              << " too close to obstacle copper" );
                    }
                }
            }
        }
    }

    BOOST_CHECK_EQUAL( problems, 0 );

    // Stage windows keep clear of every blocked span
    for( const BUNDLE::WINDOW& w : aBundle.Windows() )
    {
        BOOST_CHECK_MESSAGE( !inside( aBundle.Blocked( FRONT ), w.m_s0, w.m_s1 )
                                     && !inside( aBundle.Blocked( BACK ), w.m_s0, w.m_s1 ),
                             "stage " << w.m_stage << " window " << w.m_s0 << " .. " << w.m_s1
                                      << " overlaps a blocked span" );
    }
}


/// A track across the straight spine at x, from y = -aHalf to y = aHalf (mm).
OBSTACLES::TRACK across( double aX, double aHalf, double aWidth, int aLayer, double aLean = 0.0 )
{
    return { SEG( VECTOR2I( mm( aX - aLean ), mm( -aHalf ) ), VECTOR2I( mm( aX + aLean ), mm( aHalf ) ) ),
             mm( aWidth ), aLayer };
}

} // namespace


BOOST_AUTO_TEST_SUITE( PnsBraidBundle )


BOOST_AUTO_TEST_CASE( IdentityStaysOnFront )
{
    CASE c{ straightSpine(), { 0, 1, 2, 3 }, { 0, 1, 2, 3 } };

    std::vector<BUNDLE::PAD_END> starts, ends;
    std::unique_ptr<BUNDLE>      bundle = buildCase( c, starts, ends );

    checkBundle( *bundle, starts, ends, params() );
    picture( *bundle );

    BOOST_CHECK_EQUAL( bundle->Plan()->StageCount(), 0 );
    BOOST_CHECK_EQUAL( bundle->ViaCount(), 0 );
    BOOST_CHECK( bundle->Windows().empty() );

    // No stage, so the lanes pack at track width plus clearance
    BOOST_CHECK_LT( bundle->Pitch(), params().m_viaDiameter + params().m_clearance );

    // One body track per net, and a fan at each end
    for( const BUNDLE::RUN& run : bundle->Runs() )
    {
        BOOST_CHECK_EQUAL( bodyPieces( run ).size(), 1 );
        BOOST_CHECK( run.m_startFan == BUNDLE::FAN_HOW::STRAIGHT );
        BOOST_CHECK( run.m_endFan == BUNDLE::FAN_HOW::STRAIGHT );
    }
}


BOOST_AUTO_TEST_CASE( SwapDivesOneNet )
{
    CASE c{ straightSpine(), { 0, 1, 2, 3 }, { 0, 2, 1, 3 } };

    std::vector<BUNDLE::PAD_END> starts, ends;
    std::unique_ptr<BUNDLE>      bundle = buildCase( c, starts, ends );

    checkBundle( *bundle, starts, ends, params() );
    picture( *bundle );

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
    picture( *bundle );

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
    picture( *bundle );
    BOOST_CHECK_GT( bundle->ViaCount(), 0 );
}


/**
 * Ties across the spine (trial finding 4): two-row headers at both ends, each pair of a row's
 * pads at one place across the spine.  Ties were broken by distance along the spine, which
 * points away from the pads at the start and into them at the end, so every pair sorted in
 * opposite orders at the two ends: three stages where none is needed.  Tied pads now follow
 * the other end's order, and a spine turned a little either way (the pairs near-tied) keeps
 * the same orders.
 */
BOOST_AUTO_TEST_CASE( TiedPadsDoNotCross )
{
    for( int tilt : { 0, mm( 0.3 ), -mm( 0.3 ) } )
    {
        std::vector<VECTOR2I>        spine = { VECTOR2I( 0, 0 ), VECTOR2I( mm( 60 ), tilt ) };
        std::vector<BUNDLE::PAD_END> starts, ends;

        // Pair k: net 2k in the row nearer the body, 2k + 1 in the row behind it
        for( int k = 0; k < 3; k++ )
        {
            const int across = ( k - 1 ) * mm( 2.54 );

            for( int row = 0; row < 2; row++ )
            {
                const int net = 2 * k + row;
                starts.push_back( { VECTOR2I( -mm( 3 ) - row * mm( 2.54 ), across ), net } );
                ends.push_back( { VECTOR2I( mm( 63 ) + row * mm( 2.54 ), across ), net } );
            }
        }

        BUNDLE bundle( starts, ends, spine, params() );
        picture( bundle, nullptr, "_" + std::to_string( tilt ) );

        BOOST_REQUIRE( bundle.Plan() );
        BOOST_TEST_MESSAGE( "tilt " << tilt << ": " << bundle.Plan()->StageCount() << " stages" );
        BOOST_CHECK_EQUAL( bundle.Plan()->StageCount(), 0 );
        BOOST_CHECK( bundle.Plan()->StartOrder() == bundle.Plan()->TargetOrder() );

        // Nothing for the spine's direction to decide: each pair together, in order across.
        // (Hero finding 9: a pair off to one side may put its near row's net on the pads' side
        // when that is what lets both fans in.)
        const std::vector<int>& order = bundle.Plan()->StartOrder();

        BOOST_REQUIRE_EQUAL( order.size(), 6 );

        for( int k = 0; k < 6; k += 2 )
            BOOST_CHECK_EQUAL( order[k] / 2, order[k + 1] / 2 );

        BOOST_CHECK( ( order[0] / 2 == 2 && order[4] / 2 == 0 )
                     || ( order[0] / 2 == 0 && order[4] / 2 == 2 ) );
    }

    // Tied at one end only: the tie follows the other end, no crossing
    std::vector<BUNDLE::PAD_END> starts = { { VECTOR2I( -mm( 3 ), 0 ), 0 },
                                            { VECTOR2I( -mm( 5.54 ), 0 ), 1 } };
    std::vector<BUNDLE::PAD_END> ends = { { VECTOR2I( mm( 63 ), mm( 1 ) ), 1 },
                                          { VECTOR2I( mm( 63 ), -mm( 1 ) ), 0 } };
    std::vector<BUNDLE::PAD_END> ends2 = { { VECTOR2I( mm( 63 ), mm( 1 ) ), 0 },
                                           { VECTOR2I( mm( 63 ), -mm( 1 ) ), 1 } };

    for( const std::vector<BUNDLE::PAD_END>& e : { ends, ends2 } )
    {
        BUNDLE bundle( starts, e, straightSpine(), params() );

        BOOST_REQUIRE( bundle.Plan() );
        BOOST_CHECK_EQUAL( bundle.Plan()->StageCount(), 0 );
    }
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
    picture( *bundle );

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
    picture( *bundle );
}


BOOST_AUTO_TEST_CASE( ShortSpineSaysItDoesNotFit )
{
    CASE c{ { VECTOR2I( 0, 0 ), VECTOR2I( mm( 6 ), 0 ) }, { 0, 1, 2, 3 }, { 3, 2, 1, 0 } };

    std::vector<BUNDLE::PAD_END> starts, ends;
    std::unique_ptr<BUNDLE>      bundle = buildCase( c, starts, ends );

    BOOST_REQUIRE( bundle->IsValid() );
    picture( *bundle );
    BOOST_CHECK( !bundle->Fits() );

    // Still the plan's vias, still connected
    BOOST_CHECK_EQUAL( bundle->ViaCount(), bundle->Plan()->ViaCount() );
}


BOOST_AUTO_TEST_CASE( NoCallbacksIsMilestoneThree )
{
    // Callbacks that never block change nothing: same windows, same runs
    CASE c{ straightSpine(), { 0, 1, 2, 3, 4 }, { 2, 0, 4, 1, 3 } };

    std::vector<BUNDLE::PAD_END> starts, ends;
    padsFor( c.m_spine, c.m_start, c.m_target, starts, ends );

    OBSTACLES empty;
    BUNDLE    plain( starts, ends, c.m_spine, params() );
    BUNDLE    probed( starts, ends, c.m_spine, empty.Params() );

    BOOST_REQUIRE( plain.IsValid() && probed.IsValid() );
    BOOST_CHECK_EQUAL( plain.ProbeCount(), 0 );
    BOOST_CHECK_GT( probed.ProbeCount(), 0 );
    BOOST_CHECK( probed.Blocked( FRONT ).empty() && probed.Blocked( BACK ).empty() );
    BOOST_REQUIRE_EQUAL( plain.Windows().size(), probed.Windows().size() );

    for( size_t k = 0; k < plain.Windows().size(); k++ )
    {
        BOOST_CHECK_EQUAL( plain.Windows()[k].m_s0, probed.Windows()[k].m_s0 );
        BOOST_CHECK_EQUAL( plain.Windows()[k].m_s1, probed.Windows()[k].m_s1 );
    }

    for( size_t i = 0; i < plain.Runs().size(); i++ )
    {
        const BUNDLE::RUN& a = plain.Runs()[i];
        const BUNDLE::RUN& b = probed.Runs()[i];
        BOOST_REQUIRE_EQUAL( a.m_pieces.size(), b.m_pieces.size() );

        for( size_t k = 0; k < a.m_pieces.size(); k++ )
        {
            BOOST_CHECK( a.m_pieces[k].m_pos == b.m_pieces[k].m_pos );
            BOOST_CHECK( a.m_pieces[k].m_line.CPoints() == b.m_pieces[k].m_line.CPoints() );
        }
    }

    checkBundle( probed, starts, ends, params() );
    picture( probed, &empty );
}


BOOST_AUTO_TEST_CASE( FrontCrossingIsAnUnderpass )
{
    // Straight through, no stage; an F.Cu track crosses the middle
    CASE c{ straightSpine(), { 0, 1, 2, 3 }, { 0, 1, 2, 3 } };

    std::vector<BUNDLE::PAD_END> starts, ends;
    padsFor( c.m_spine, c.m_start, c.m_target, starts, ends );

    OBSTACLES obstacles;
    obstacles.m_tracks.push_back( across( 30, 5, 0.3, FRONT, 1.0 ) );

    BUNDLE bundle( starts, ends, c.m_spine, obstacles.Params() );
    BUNDLE without( starts, ends, c.m_spine, params() );

    // Every net down and up: two vias per net more than without
    checkBundle( bundle, starts, ends, params(), without.ViaCount() + 2 * 4 );
    checkObstacles( bundle, obstacles );
    picture( bundle, &obstacles );

    BOOST_CHECK( bundle.Blocked( BACK ).empty() );
    BOOST_REQUIRE_EQUAL( bundle.Blocked( FRONT ).size(), 1 );
    BOOST_REQUIRE_EQUAL( bundle.Underpasses().size(), 1 );

    const BUNDLE::SPAN& under = bundle.Underpasses().front();
    const BUNDLE::SPAN& front = bundle.Blocked( FRONT ).front();

    BOOST_CHECK_LT( under.m_s0, front.m_s0 );
    BOOST_CHECK_GT( under.m_s1, front.m_s1 );

    // A via in every lane needs a via's pitch, even with no stage
    BOOST_CHECK_GE( bundle.Pitch(), params().m_viaDiameter + params().m_clearance );

    // Lane order unchanged: every net on B.Cu across it in its own lane
    for( const BUNDLE::RUN& run : bundle.Runs() )
    {
        BOOST_REQUIRE_EQUAL( run.m_backSpans.size(), 1 );
        BOOST_CHECK_EQUAL( run.m_backSpans[0].m_s0, under.m_s0 );
        BOOST_CHECK_EQUAL( run.m_backSpans[0].m_s1, under.m_s1 );
    }
}


BOOST_AUTO_TEST_CASE( BackCrossingKeepsStagesClear )
{
    // The full reversal's stages would run through x = 20 mm; a B.Cu track crosses there
    CASE c{ straightSpine(), { 0, 1, 2, 3, 4, 5 }, { 5, 4, 3, 2, 1, 0 } };

    std::vector<BUNDLE::PAD_END> starts, ends;
    padsFor( c.m_spine, c.m_start, c.m_target, starts, ends );

    BUNDLE without( starts, ends, c.m_spine, params() );

    bool overlapped = false;

    for( const BUNDLE::WINDOW& w : without.Windows() )
        overlapped |= w.m_s0 < mm( 21 ) && w.m_s1 > mm( 19 );

    BOOST_REQUIRE_MESSAGE( overlapped, "the crossing must sit where a stage would go" );

    OBSTACLES obstacles;
    obstacles.m_tracks.push_back( across( 20, 6, 0.25, BACK, 2.0 ) );

    BUNDLE bundle( starts, ends, c.m_spine, obstacles.Params() );

    checkBundle( bundle, starts, ends, params() );
    checkObstacles( bundle, obstacles );
    picture( bundle, &obstacles );

    BOOST_CHECK( bundle.Underpasses().empty() );
    BOOST_CHECK( bundle.Blocked( FRONT ).empty() );
    BOOST_CHECK_EQUAL( bundle.Blocked( BACK ).size(), 1 );
    BOOST_CHECK_EQUAL( bundle.ViaCount(), 10 );
}


BOOST_AUTO_TEST_CASE( GroupStaysDownThroughUnderpass )
{
    // One swap, then an F.Cu crossing: the diving net stays down from its stage through the
    // underpass instead of surfacing and diving again
    CASE c{ straightSpine(), { 0, 1, 2, 3 }, { 0, 2, 1, 3 } };

    std::vector<BUNDLE::PAD_END> starts, ends;
    padsFor( c.m_spine, c.m_start, c.m_target, starts, ends );

    OBSTACLES obstacles;
    obstacles.m_tracks.push_back( across( 30, 5, 0.3, FRONT ) );

    BUNDLE bundle( starts, ends, c.m_spine, obstacles.Params() );

    const int separately = bundle.Plan()->ViaCount() + 2 * 4;

    checkBundle( bundle, starts, ends, params(), separately - 2 );
    checkObstacles( bundle, obstacles );
    picture( bundle, &obstacles );

    BOOST_CHECK_LT( bundle.ViaCount(), separately );
    BOOST_REQUIRE_EQUAL( bundle.Windows().size(), 1 );
    BOOST_REQUIRE_EQUAL( bundle.Underpasses().size(), 1 );

    const BUNDLE::WINDOW& w = bundle.Windows().front();
    const BUNDLE::SPAN&   under = bundle.Underpasses().front();

    BOOST_CHECK_LT( w.m_s1, under.m_s0 );

    const int diver = bundle.Plan()->StageNets( 0 ).front();
    const BUNDLE::RUN* run = bundle.RunOf( diver );
    BOOST_REQUIRE( run );
    BOOST_REQUIRE_EQUAL( run->m_backSpans.size(), 1 );
    BOOST_CHECK_EQUAL( run->m_backSpans[0].m_s0, w.m_s0 );
    BOOST_CHECK_EQUAL( run->m_backSpans[0].m_s1, under.m_s1 );
}


/**
 * The window rules a nudge must keep: stage order, each window its unnudged length, inside the
 * body, a gap clear of its neighbours and of every underpass.
 */
void checkWindows( const BUNDLE& aBundle )
{
    const std::vector<BUNDLE::WINDOW>& windows = aBundle.Windows();
    const std::vector<BUNDLE::WINDOW>& base = aBundle.BaseWindows();
    const double                       gap = aBundle.Pitch();
    const double                       eps = 1e-3;

    BOOST_REQUIRE_EQUAL( windows.size(), base.size() );

    for( size_t k = 0; k < windows.size(); k++ )
    {
        const BUNDLE::WINDOW& w = windows[k];

        BOOST_TEST_CONTEXT( "stage " << k << " window " << w.m_s0 << " .. " << w.m_s1 )
        {
            BOOST_CHECK_EQUAL( w.m_stage, (int) k );
            BOOST_CHECK_CLOSE_FRACTION( w.m_s1 - w.m_s0, base[k].m_s1 - base[k].m_s0, 1e-9 );
            BOOST_CHECK_GE( w.m_s0, aBundle.Runway() + gap - eps );
            BOOST_CHECK_LE( w.m_s1, aBundle.Length() - aBundle.Runway() - gap + eps );

            if( k > 0 )
                BOOST_CHECK_GE( w.m_s0, windows[k - 1].m_s1 + gap - eps );

            for( const BUNDLE::SPAN& under : aBundle.Underpasses() )
            {
                BOOST_CHECK_MESSAGE( under.m_s0 - gap >= w.m_s1 - eps
                                             || under.m_s1 + gap <= w.m_s0 + eps,
                                     "within a gap of the underpass " << under.m_s0 << " .. "
                                                                       << under.m_s1 );
            }
        }
    }
}


/// The bundle of aCase with aNudges asked for, over aObstacles (none if null).
std::unique_ptr<BUNDLE> nudged( const CASE& aCase, const std::vector<double>& aNudges,
                                std::vector<BUNDLE::PAD_END>& aStarts,
                                std::vector<BUNDLE::PAD_END>& aEnds,
                                const OBSTACLES* aObstacles = nullptr )
{
    padsFor( aCase.m_spine, aCase.m_start, aCase.m_target, aStarts, aEnds );

    BUNDLE::PARAMS p = aObstacles ? aObstacles->Params() : params();
    p.m_stageNudges = aNudges;
    return std::make_unique<BUNDLE>( aStarts, aEnds, aCase.m_spine, p );
}


BOOST_AUTO_TEST_CASE( StageNudgeMovesWindow )
{
    CASE c{ straightSpine(), { 0, 1, 2, 3, 4, 5 }, { 5, 4, 3, 2, 1, 0 } };

    std::vector<BUNDLE::PAD_END> starts, ends;
    std::unique_ptr<BUNDLE>      base = buildCase( c, starts, ends );

    const std::vector<BUNDLE::WINDOW> windows = base->Windows();
    const int                         last = (int) windows.size() - 1;

    BOOST_REQUIRE_GE( windows.size(), 2 );
    BOOST_REQUIRE_LT( windows[last].m_s1 + mm( 3 ),
                      base->Length() - base->Runway() - base->Pitch() );

    // Unnudged, the base windows are the windows
    for( size_t k = 0; k < windows.size(); k++ )
        BOOST_CHECK_EQUAL( base->BaseWindows()[k].m_s0, windows[k].m_s0 );

    // Legal: the last stage moves exactly as asked, nobody else moves, every check holds
    {
        std::vector<double> nudges( last + 1, 0.0 );
        nudges[last] = mm( 3 );

        std::unique_ptr<BUNDLE> b = nudged( c, nudges, starts, ends );

        checkBundle( *b, starts, ends, params() );
        checkWindows( *b );
        picture( *b );

        BOOST_CHECK_CLOSE_FRACTION( b->Windows()[last].m_s0, windows[last].m_s0 + mm( 3 ), 1e-12 );
        BOOST_CHECK_CLOSE_FRACTION( b->StageNudge( last ), mm( 3 ), 1e-9 );
        BOOST_CHECK_EQUAL( b->BaseWindows()[last].m_s0, windows[last].m_s0 );

        for( int k = 0; k < last; k++ )
            BOOST_CHECK_EQUAL( b->Windows()[k].m_s0, windows[k].m_s0 );
    }

    // Onto the next window: it stops a gap short of it, and that one stays put.  The windows
    // are packed back to back, so first the last one moves on to make room.
    {
        std::vector<double> nudges( last + 1, 0.0 );
        nudges[last - 1] = mm( 20 );
        nudges[last] = mm( 3 );

        std::unique_ptr<BUNDLE> b = nudged( c, nudges, starts, ends );

        checkBundle( *b, starts, ends, params() );
        checkWindows( *b );

        BOOST_CHECK_GT( b->StageNudge( last - 1 ), 0.0 );
        BOOST_CHECK_LT( b->StageNudge( last - 1 ), mm( 20 ) );
        BOOST_CHECK_CLOSE_FRACTION( b->Windows()[last].m_s0, windows[last].m_s0 + mm( 3 ), 1e-12 );
        BOOST_CHECK_GE( b->Windows()[last - 1].m_s1 + b->Pitch(),
                        b->Windows()[last].m_s0 - params().m_trackWidth / 2.0 - 1e-3 );
    }

    // Packed against its neighbour, a stage asked forward stays where it is
    {
        std::unique_ptr<BUNDLE> b = nudged( c, { (double) mm( 20 ) }, starts, ends );

        checkBundle( *b, starts, ends, params() );
        checkWindows( *b );

        BOOST_CHECK_EQUAL( b->Windows()[0].m_s0, windows[0].m_s0 );
        BOOST_CHECK_EQUAL( b->Windows()[1].m_s0, windows[1].m_s0 );
    }

    // Past either end of the body: it stops at the end, and the bundle is still a legal one
    for( double far : { -mm( 100 ), mm( 100 ) } )
    {
        BOOST_TEST_CONTEXT( "nudge " << far )
        {
            std::vector<double> nudges( last + 1, far );
            std::unique_ptr<BUNDLE> b = nudged( c, nudges, starts, ends );

            checkBundle( *b, starts, ends, params() );
            checkWindows( *b );

            if( far < 0 )
                BOOST_CHECK_EQUAL( b->Windows()[0].m_s0, windows[0].m_s0 );
            else
                BOOST_CHECK_GT( b->Windows()[last].m_s0, windows[last].m_s0 );
        }
    }
}


BOOST_AUTO_TEST_CASE( StageNudgeSnapsOffBlockedSpan )
{
    // The full reversal again, with B.Cu copper across the spine past the stages
    CASE c{ straightSpine(), { 0, 1, 2, 3, 4, 5 }, { 5, 4, 3, 2, 1, 0 } };

    OBSTACLES obstacles;
    obstacles.m_tracks.push_back( across( 40, 6, 0.25, BACK ) );

    std::vector<BUNDLE::PAD_END> starts, ends;
    std::unique_ptr<BUNDLE>      base = nudged( c, {}, starts, ends, &obstacles );

    BOOST_REQUIRE_EQUAL( base->Blocked( BACK ).size(), 1 );

    const BUNDLE::SPAN   blocked = base->Blocked( BACK ).front();
    const int            last = (int) base->Windows().size() - 1;
    const BUNDLE::WINDOW w = base->Windows()[last];
    const double         length = w.m_s1 - w.m_s0;

    BOOST_REQUIRE_MESSAGE( w.m_s1 < blocked.m_s0, "the copper must lie past the last stage" );

    // Ask for the last window centred on the blocked span
    const double target = ( blocked.m_s0 + blocked.m_s1 ) / 2.0 - length / 2.0;
    std::vector<double> nudges( last + 1, 0.0 );
    nudges[last] = target - w.m_s0;

    std::unique_ptr<BUNDLE> b = nudged( c, nudges, starts, ends, &obstacles );

    checkBundle( *b, starts, ends, params() );
    checkObstacles( *b, obstacles );
    checkWindows( *b );
    picture( *b, &obstacles );

    const BUNDLE::WINDOW& moved = b->Windows()[last];

    BOOST_TEST_MESSAGE( "asked " << target << ", got " << moved.m_s0 << ", blocked "
                                 << blocked.m_s0 << " .. " << blocked.m_s1 );

    // Off the copper, on the nearest side: no further than half the window and half the span
    BOOST_CHECK( moved.m_s1 <= blocked.m_s0 || moved.m_s0 >= blocked.m_s1 );
    BOOST_CHECK_LE( std::abs( moved.m_s0 - target ),
                    length / 2.0 + ( blocked.m_s1 - blocked.m_s0 ) / 2.0 + mm( 0.5 ) );
    BOOST_CHECK_GT( moved.m_s0, w.m_s0 );
}


BOOST_AUTO_TEST_CASE( StageNudgeKeepsUnderpassMerge )
{
    // GroupStaysDownThroughUnderpass, its one stage nudged
    CASE c{ straightSpine(), { 0, 1, 2, 3 }, { 0, 2, 1, 3 } };

    OBSTACLES obstacles;
    obstacles.m_tracks.push_back( across( 30, 5, 0.3, FRONT ) );

    std::vector<BUNDLE::PAD_END> starts, ends;
    std::unique_ptr<BUNDLE>      base = nudged( c, {}, starts, ends, &obstacles );

    const int separately = base->Plan()->ViaCount() + 2 * 4;
    const int diver = base->Plan()->StageNets( 0 ).front();

    BOOST_REQUIRE_EQUAL( base->Windows().size(), 1 );
    BOOST_REQUIRE_EQUAL( base->Underpasses().size(), 1 );
    BOOST_REQUIRE_EQUAL( base->ViaCount(), separately - 2 );

    const BUNDLE::WINDOW w = base->Windows().front();
    const BUNDLE::SPAN   under = base->Underpasses().front();

    // A little back: still close enough that the diver stays down through the underpass
    {
        std::unique_ptr<BUNDLE> b = nudged( c, { -(double) mm( 1 ) }, starts, ends, &obstacles );

        checkBundle( *b, starts, ends, params(), separately - 2 );
        checkObstacles( *b, obstacles );
        checkWindows( *b );

        BOOST_CHECK_CLOSE_FRACTION( b->Windows()[0].m_s0, w.m_s0 - mm( 1 ), 1e-12 );

        const BUNDLE::RUN* run = b->RunOf( diver );
        BOOST_REQUIRE( run );
        BOOST_REQUIRE_EQUAL( run->m_backSpans.size(), 1 );
        BOOST_CHECK_EQUAL( run->m_backSpans[0].m_s0, b->Windows()[0].m_s0 );
        BOOST_CHECK_EQUAL( run->m_backSpans[0].m_s1, under.m_s1 );
    }

    // Far back: the diver surfaces after its stage and dives again for the underpass
    {
        std::unique_ptr<BUNDLE> b = nudged( c, { -(double) mm( 10 ) }, starts, ends, &obstacles );

        checkBundle( *b, starts, ends, params(), separately );
        checkObstacles( *b, obstacles );
        checkWindows( *b );
        picture( *b, &obstacles );

        const BUNDLE::RUN* run = b->RunOf( diver );
        BOOST_REQUIRE( run );
        BOOST_CHECK_EQUAL( run->m_backSpans.size(), 2 );
    }

    // Into the underpass: it may not stand within a gap of it, so it snaps clear, and the
    // merge follows wherever it lands
    for( double into : { mm( 3 ), mm( 5 ), mm( 8 ) } )
    {
        BOOST_TEST_CONTEXT( "nudge " << into )
        {
            std::unique_ptr<BUNDLE> b = nudged( c, std::vector<double>{ into }, starts, ends, &obstacles );
            const BUNDLE::RUN*      run = b->RunOf( diver );

            BOOST_REQUIRE( run );

            const bool merged = run->m_backSpans.size() == 1;

            checkBundle( *b, starts, ends, params(), separately - ( merged ? 2 : 0 ) );
            checkObstacles( *b, obstacles );
            checkWindows( *b );

            BOOST_TEST_MESSAGE( "nudge " << into << ": window at " << b->Windows()[0].m_s0
                                         << ", " << ( merged ? "merged" : "not merged" ) );
        }
    }
}


/// The user's vertices are all still on the deflected spine, in order.
void checkUserVertices( const BUNDLE& aBundle, const std::vector<VECTOR2I>& aSpine )
{
    const std::vector<VECTOR2I>& deflected = aBundle.DeflectedSpine();
    size_t                       k = 0;

    for( const VECTOR2I& p : deflected )
    {
        if( k < aSpine.size() && ( p - aSpine[k] ).EuclideanNorm() <= 1 )
            k++;
    }

    BOOST_CHECK_MESSAGE( k == aSpine.size(), "only " << k << " of the user's " << aSpine.size()
                                                     << " spine vertices kept" );
}


void reportDetours( const BUNDLE& aBundle )
{
    for( const BUNDLE::DEFLECTION& d : aBundle.Deflections() )
    {
        BOOST_TEST_MESSAGE( "detour " << d.m_from << " .. " << d.m_to << " shift "
                                      << d.m_shift / 1e6 << " mm" );
    }
}


BOOST_AUTO_TEST_CASE( HoleOnCentrelineDeflects )
{
    // A through-hole pad in the middle of the bundle, a stage to do as well: copper on both
    // layers, so no underpass.  The spine swings to one side, the smaller shift, and back;
    // the stage and everything else work on the deflected spine.
    CASE c{ straightSpine(), { 0, 1, 2, 3 }, { 0, 2, 1, 3 } };

    std::vector<BUNDLE::PAD_END> starts, ends;
    padsFor( c.m_spine, c.m_start, c.m_target, starts, ends );

    OBSTACLES obstacles;
    obstacles.m_holes.push_back( { VECTOR2I( mm( 30 ), mm( 0.3 ) ), mm( 1.5 ) } );

    BUNDLE bundle( starts, ends, c.m_spine, obstacles.Params() );
    picture( bundle, &obstacles );
    reportDetours( bundle );

    checkBundle( bundle, starts, ends, params() );
    checkObstacles( bundle, obstacles );
    checkUserVertices( bundle, c.m_spine );

    BOOST_CHECK_EQUAL( bundle.BlockedBothCount(), 0 );
    BOOST_REQUIRE_EQUAL( bundle.Deflections().size(), 1 );

    // The hole sits 0.3 mm left of the centreline: right (negative) is the shorter way past.
    // Either way it is no more than the half width plus the hole's reach plus a step, the
    // bundle's half width where no via is near: detours are found for the tight bundle.
    const BUNDLE::DEFLECTION& d = bundle.Deflections().front();
    const double half = ( bundle.TightWidth() - bundle.TightPitch() ) / 2.0;
    const double reach = half + mm( 0.75 ) + params().m_trackWidth / 2.0 + params().m_clearance;

    BOOST_CHECK_LT( d.m_shift, 0.0 );
    BOOST_CHECK_GE( std::abs( d.m_shift ), reach - mm( 0.3 ) - 1.0 );
    BOOST_CHECK_LE( std::abs( d.m_shift ), reach - mm( 0.3 ) + bundle.TightPitch() / 2.0 + 1.0 );

    // The detour is around the hole, the stage happens somewhere
    BOOST_CHECK_LT( d.m_from.x, mm( 30 ) );
    BOOST_CHECK_GT( d.m_to.x, mm( 30 ) );
    BOOST_CHECK_EQUAL( bundle.Windows().size(), 1 );
}


BOOST_AUTO_TEST_CASE( HoleNearEdgeDeflectsAway )
{
    // A hole biting into the left edge of the bundle: the bundle moves right, a little
    CASE c{ straightSpine(), { 0, 1, 2, 3 }, { 0, 1, 2, 3 } };

    std::vector<BUNDLE::PAD_END> starts, ends;
    padsFor( c.m_spine, c.m_start, c.m_target, starts, ends );

    OBSTACLES obstacles;
    obstacles.m_holes.push_back( { VECTOR2I( mm( 30 ), mm( 1.4 ) ), mm( 1.0 ) } );

    BUNDLE bundle( starts, ends, c.m_spine, obstacles.Params() );
    picture( bundle, &obstacles );
    reportDetours( bundle );

    checkBundle( bundle, starts, ends, params() );
    checkObstacles( bundle, obstacles );
    checkUserVertices( bundle, c.m_spine );

    BOOST_CHECK_EQUAL( bundle.BlockedBothCount(), 0 );
    BOOST_REQUIRE_EQUAL( bundle.Deflections().size(), 1 );
    // The shift is found at the via pitch the hole forced (half width 1.2 mm, lane edge to
    // reach 0.6 mm right, in half-pitch steps of 0.4 mm): 0.8 mm.  Once past the hole the bundle
    // needs no vias and drops to the track pitch, so the detour is wider than it now needs.
    BOOST_CHECK_LT( bundle.Deflections().front().m_shift, 0.0 );
    BOOST_CHECK_LE( std::abs( bundle.Deflections().front().m_shift ), mm( 0.81 ) );
}


BOOST_AUTO_TEST_CASE( TwoHolesCloseTogether )
{
    // Two holes 4 mm apart on either side of the centreline: too close for two detours of
    // their own, so one detour passes both, or two do; either way nothing is blocked on both
    CASE c{ straightSpine(), { 0, 1, 2, 3 }, { 3, 2, 1, 0 } };

    std::vector<BUNDLE::PAD_END> starts, ends;
    padsFor( c.m_spine, c.m_start, c.m_target, starts, ends );

    OBSTACLES obstacles;
    obstacles.m_holes.push_back( { VECTOR2I( mm( 28 ), mm( 0.4 ) ), mm( 1.2 ) } );
    obstacles.m_holes.push_back( { VECTOR2I( mm( 32 ), mm( -0.2 ) ), mm( 1.2 ) } );

    BUNDLE bundle( starts, ends, c.m_spine, obstacles.Params() );
    picture( bundle, &obstacles );
    reportDetours( bundle );

    checkBundle( bundle, starts, ends, params() );
    checkObstacles( bundle, obstacles );
    checkUserVertices( bundle, c.m_spine );

    BOOST_CHECK_EQUAL( bundle.BlockedBothCount(), 0 );
    BOOST_CHECK_GE( bundle.Deflections().size(), 1 );
}


BOOST_AUTO_TEST_CASE( WallCannotBePassed )
{
    // A row of holes across the whole way, wider than any detour may swing: no detour, no
    // underpass through it: a problem, with where, and the spine as the user drew it
    CASE c{ straightSpine(), { 0, 1, 2, 3 }, { 0, 2, 1, 3 } };

    std::vector<BUNDLE::PAD_END> starts, ends;
    padsFor( c.m_spine, c.m_start, c.m_target, starts, ends );

    OBSTACLES obstacles;

    for( double y = -20.0; y <= 20.0; y += 1.0 )
        obstacles.m_holes.push_back( { VECTOR2I( mm( 30 ), mm( y ) ), mm( 0.8 ) } );

    BUNDLE bundle( starts, ends, c.m_spine, obstacles.Params() );
    picture( bundle, &obstacles );

    BOOST_REQUIRE( bundle.IsValid() );
    BOOST_CHECK( !bundle.Fits() );
    BOOST_CHECK( bundle.Deflections().empty() );
    BOOST_CHECK( bundle.DeflectedSpine() == c.m_spine );

    int both = 0;

    for( const BUNDLE::PROBLEM& problem : bundle.Problems() )
    {
        if( problem.m_kind == BUNDLE::PROBLEM_KIND::BLOCKED_BOTH )
        {
            both++;
            BOOST_CHECK_LE( problem.m_s0, mm( 30 ) );
            BOOST_CHECK_GE( problem.m_s1, mm( 30 ) );
        }
    }

    BOOST_CHECK_EQUAL( both, 1 );
    BOOST_CHECK_EQUAL( bundle.BlockedBothCount(), 1 );

    for( const BUNDLE::SPAN& under : bundle.Underpasses() )
        BOOST_CHECK( under.m_s1 < mm( 29 ) || under.m_s0 > mm( 31 ) );

    // The stage still keeps clear of it, and nothing else went wrong
    for( const BUNDLE::WINDOW& w : bundle.Windows() )
        BOOST_CHECK( w.m_s1 < mm( 29 ) || w.m_s0 > mm( 31 ) );

    BOOST_CHECK_EQUAL( bundle.Problems().size(), 1 );
    BOOST_CHECK_EQUAL( bundle.ViaCount(), bundle.Plan()->ViaCount() );
}


/**
 * A hole of aDiameter mm at aHole (mm) on a spine through aSpine (mm), four nets with a swap:
 * the bundle must get past it, wherever on the spine it sits, with every spacing and obstacle
 * check as strict as on a straight.  The user's vertices may move when the detour moves a
 * corner; the drawn spine itself is not the bundle's to change.
 */
void detourCase( const std::vector<VECTOR2D>& aSpine, const std::vector<VECTOR2D>& aHoles,
                 double aDiameter )
{
    std::vector<VECTOR2I> spine;

    for( const VECTOR2D& p : aSpine )
        spine.emplace_back( mm( p.x ), mm( p.y ) );

    CASE c{ spine, { 0, 1, 2, 3 }, { 0, 2, 1, 3 } };

    std::vector<BUNDLE::PAD_END> starts, ends;
    padsFor( c.m_spine, c.m_start, c.m_target, starts, ends );

    OBSTACLES obstacles;

    for( const VECTOR2D& hole : aHoles )
        obstacles.m_holes.push_back( { VECTOR2I( mm( hole.x ), mm( hole.y ) ), mm( aDiameter ) } );

    BUNDLE bundle( starts, ends, c.m_spine, obstacles.Params() );
    picture( bundle, &obstacles );
    reportDetours( bundle );

    checkBundle( bundle, starts, ends, params() );
    checkObstacles( bundle, obstacles );

    BOOST_CHECK_EQUAL( bundle.BlockedBothCount(), 0 );
    BOOST_CHECK_GE( bundle.Deflections().size(), 1 );
    BOOST_CHECK_EQUAL( bundle.Windows().size(), 1 );
}


void detourCase( const std::vector<VECTOR2D>& aSpine, const VECTOR2D& aHole, double aDiameter )
{
    detourCase( aSpine, std::vector<VECTOR2D>{ aHole }, aDiameter );
}


const std::vector<VECTOR2D> BENT = { VECTOR2D( 0, 0 ), VECTOR2D( 30, 0 ), VECTOR2D( 55, 25 ) };


BOOST_AUTO_TEST_CASE( HoleAtCorner )
{
    detourCase( BENT, VECTOR2D( 30, 0 ), 1.5 );
}


BOOST_AUTO_TEST_CASE( HoleJustBeforeCorner )
{
    detourCase( BENT, VECTOR2D( 27.5, 0.2 ), 1.5 );
}


BOOST_AUTO_TEST_CASE( HoleJustAfterCorner )
{
    detourCase( BENT, VECTOR2D( 31.8, 1.6 ), 1.5 );
}


BOOST_AUTO_TEST_CASE( HoleOnShortStretch )
{
    // An 11 mm diagonal between two bends, the hole in its middle
    detourCase( { VECTOR2D( 0, 0 ), VECTOR2D( 25, 0 ), VECTOR2D( 33, 8 ), VECTOR2D( 60, 8 ) },
                VECTOR2D( 29, 4.2 ), 1.5 );
}


BOOST_AUTO_TEST_CASE( HoleNearStart )
{
    detourCase( { VECTOR2D( 0, 0 ), VECTOR2D( 60, 0 ) }, VECTOR2D( 5, 0.3 ), 1.5 );
}


BOOST_AUTO_TEST_CASE( HoleNearEnd )
{
    detourCase( { VECTOR2D( 0, 0 ), VECTOR2D( 60, 0 ) }, VECTOR2D( 55, 0.3 ), 1.5 );
}


/**
 * Obstacles closer to an end than a detour's ramp back (problem 2 of the robustness round): the
 * body runs shifted to that end and the fan starts from there, instead of the obstacle staying
 * blocked on both layers.  At the very end, at the very start, and the gauntlet's case: two
 * vias side by side on the last leg of a bent spine, a few millimetres from its end.
 */
BOOST_AUTO_TEST_CASE( HoleAtTheVeryEnd )
{
    detourCase( { VECTOR2D( 0, 0 ), VECTOR2D( 60, 0 ) }, VECTOR2D( 58.8, 0.3 ), 1.5 );
}


BOOST_AUTO_TEST_CASE( HoleAtTheVeryStart )
{
    detourCase( { VECTOR2D( 0, 0 ), VECTOR2D( 60, 0 ) }, VECTOR2D( 1.2, -0.3 ), 1.5 );
}


BOOST_AUTO_TEST_CASE( ViaPairNearBentEnd )
{
    detourCase( { VECTOR2D( 0, 0 ), VECTOR2D( 40, 0 ), VECTOR2D( 40, 30 ) },
                { VECTOR2D( 39.3, 27.5 ), VECTOR2D( 41.8, 27.5 ) }, 0.6 );
}


BOOST_AUTO_TEST_CASE( ViaMovesOffBlockedSpot )
{
    // Where the swap's first via would go, vias are not allowed: it moves
    CASE c{ straightSpine(), { 0, 1, 2, 3 }, { 0, 2, 1, 3 } };

    std::vector<BUNDLE::PAD_END> starts, ends;
    padsFor( c.m_spine, c.m_start, c.m_target, starts, ends );

    BUNDLE without( starts, ends, c.m_spine, params() );

    const int          diver = without.Plan()->StageNets( 0 ).front();
    const BUNDLE::RUN* before = without.RunOf( diver );
    BOOST_REQUIRE( before && bodyPieces( *before ).size() == 5 );

    const VECTOR2I spot = bodyPieces( *before )[1].m_pos;

    OBSTACLES obstacles;
    obstacles.m_noVia.push_back( { spot, mm( 0.8 ) } );

    BUNDLE bundle( starts, ends, c.m_spine, obstacles.Params() );

    checkBundle( bundle, starts, ends, params() );
    checkObstacles( bundle, obstacles );
    picture( bundle, &obstacles );

    // Nothing on the tracks' layers, so nothing blocked, but the via moved off the spot
    BOOST_CHECK( bundle.Blocked( FRONT ).empty() && bundle.Blocked( BACK ).empty() );

    const BUNDLE::RUN* after = bundle.RunOf( diver );
    BOOST_REQUIRE( after && bodyPieces( *after ).size() == 5 );
    BOOST_CHECK( bodyPieces( *after )[1].m_pos != spot );
    BOOST_CHECK_GE( ( bodyPieces( *after )[1].m_pos - spot ).EuclideanNorm(), mm( 0.4 ) );
    BOOST_CHECK_GT( bundle.Windows().front().m_s0, without.Windows().front().m_s0 );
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
 * Milestone 8: the fans.  A row of pads for aNets, in order from aFirst (mm) along aRow, aPitch
 * (mm) apart, each aSize (mm, along its own axes) turned to aOrient (radians, its x axis from the
 * board's); SMD on the front layer unless said otherwise.
 */
namespace
{

std::vector<BUNDLE::PAD_END> padRow( const VECTOR2D& aFirst, const VECTOR2D& aRow, double aPitch,
                                     const std::vector<int>& aNets, const VECTOR2D& aSize,
                                     double aOrient = 0.0, bool aRound = false, bool aFront = true,
                                     bool aBack = false )
{
    std::vector<BUNDLE::PAD_END> pads;

    for( size_t i = 0; i < aNets.size(); i++ )
    {
        const VECTOR2D p = aFirst + aRow * ( aPitch * i );

        BUNDLE::PAD_END pad;
        pad.m_pos = VECTOR2I( mm( p.x ), mm( p.y ) );
        pad.m_net = aNets[i];
        pad.m_size = VECTOR2I( mm( aSize.x ), mm( aSize.y ) );
        pad.m_orient = aOrient;
        pad.m_round = aRound;
        pad.m_onFront = aFront;
        pad.m_onBack = aBack;
        pads.push_back( pad );
    }

    return pads;
}


using STYLE = PNS::BRAID_FAN_PARAMS::STYLE;

/// Both fan styles, the default first.
const STYLE STYLES[] = { STYLE::CURVED, STYLE::STAIRCASE };


const char* styleName( STYLE aStyle )
{
    return aStyle == STYLE::CURVED ? "curved" : "staircase";
}


/// The test parameters, the fans in aStyle.
BUNDLE::PARAMS styleParams( STYLE aStyle )
{
    BUNDLE::PARAMS p = params();
    p.m_fan.m_style = aStyle;
    return p;
}


/// The direction a run leaves the body at its start (aAtEnd false) or end, out toward its pads.
VECTOR2D outOf( const BUNDLE& aBundle, bool aAtEnd )
{
    const std::vector<VECTOR2I>& spine = aBundle.RoundedSpine();
    const size_t                 n = spine.size();

    return aAtEnd ? unitOf( spine[n - 1] - spine[n - 2] ) : unitOf( spine[0] - spine[1] );
}


double turnAt( const SHAPE_LINE_CHAIN& aLine, int aK )
{
    const VECTOR2D in = unitOf( aLine.CPoint( aK ) - aLine.CPoint( aK - 1 ) );
    const VECTOR2D out = unitOf( aLine.CPoint( aK + 1 ) - aLine.CPoint( aK ) );

    return std::abs( std::atan2( in.x * out.y - in.y * out.x, in.Dot( out ) ) );
}


double angleBetween( const VECTOR2D& aA, const VECTOR2D& aB )
{
    return std::abs( std::atan2( aA.x * aB.y - aA.y * aB.x, aA.Dot( aB ) ) );
}


/**
 * The curved fans' own promises, on every fan track: no corner (each vertex turns at most about
 * the arc step, as the body's chords do), no bend tighter than the minimum radius (the circle
 * through every three vertices), and, where the construction made it, tangent at both ends: to
 * its lane where it meets the body, to its pad's way out where it meets the pad.  Neighbours
 * never closer than the spacing is checkBundle()'s.
 */
void checkCurves( const BUNDLE& aBundle, const BUNDLE::PARAMS& aParams,
                  const std::vector<BUNDLE::PAD_END>& aStarts,
                  const std::vector<BUNDLE::PAD_END>& aEnds )
{
    const double radius = PNS::BRAID_FAN::MinRadius( aParams );
    const double step = aParams.m_fan.m_arcStep;
    double       tightest = std::numeric_limits<double>::max();
    double       sharpest = 0.0;
    double       worstJoin = 0.0;
    int          problems = 0;

    auto padOf =
            []( const std::vector<BUNDLE::PAD_END>& aPads, int aNet ) -> const BUNDLE::PAD_END*
            {
                for( const BUNDLE::PAD_END& pad : aPads )
                {
                    if( pad.m_net == aNet )
                        return &pad;
                }

                return nullptr;
            };

    for( const BUNDLE::RUN& run : aBundle.Runs() )
    {
        const std::vector<BUNDLE::PIECE>& pieces = run.m_pieces;

        for( size_t i = 0; i < pieces.size(); i++ )
        {
            const BUNDLE::PIECE& piece = pieces[i];

            if( !piece.m_fan || piece.m_kind != BUNDLE::PIECE_KIND::TRACK )
                continue;

            // Before the body: the start's fan
            const bool atStart = std::none_of( pieces.begin(), pieces.begin() + i,
                                               []( const BUNDLE::PIECE& aP )
                                               {
                                                   return !aP.m_fan;
                                               } );
            const BUNDLE::FAN_HOW how = atStart ? run.m_startFan : run.m_endFan;

            if( how == BUNDLE::FAN_HOW::WALKED )
                continue;

            // The curve as the fan drew it: its chords (with arcs, the arcs stand for them
            // and are checked on their own: no tighter than the radius, meeting without a turn)
            const SHAPE_LINE_CHAIN& line = piece.m_chords.PointCount() > 0 ? piece.m_chords
                                                                            : piece.m_line;

            for( const SHAPE_ARC& arc : piece.m_line.CArcs() )
            {
                tightest = std::min( tightest, arc.GetRadius() );

                if( arc.GetRadius() < 0.95 * radius && problems++ < 5 )
                {
                    BOOST_ERROR( "net " << run.m_net << " fan arc at " << arc.GetArcMid()
                                        << ": radius " << arc.GetRadius() << " (least " << radius
                                        << ")" );
                }
            }

            {
                const std::vector<BRAID_QA::STROKE> strokes = BRAID_QA::OrderedStrokes( piece.m_line );

                auto dirAt =
                        []( const BRAID_QA::STROKE& aS, bool aEnd )
                        {
                            if( !aS.m_isArc )
                                return unitOf( aS.m_seg.B - aS.m_seg.A );

                            // An arc's way at its end: across its radius there
                            const VECTOR2D c( aS.m_arc.GetCenter() );
                            const VECTOR2D p( aEnd ? aS.m_arc.GetP1() : aS.m_arc.GetP0() );
                            const VECTOR2D r = p - c;
                            const VECTOR2D t( -r.y, r.x );
                            const VECTOR2D chord = VECTOR2D( aS.m_seg.B - aS.m_seg.A );
                            const double   ccw = ( VECTOR2D( aS.m_arc.GetArcMid() ) - c ).Cross( chord ) > 0.0
                                                         ? 1.0
                                                         : -1.0;
                            return t * ( ccw / t.EuclideanNorm() );
                        };

                for( size_t k = 1; k < strokes.size(); k++ )
                {
                    const double turn = angleBetween( dirAt( strokes[k - 1], true ),
                                                      dirAt( strokes[k], false ) );

                    sharpest = std::max( sharpest, turn );

                    if( turn > 1.3 * step && problems++ < 5 )
                    {
                        BOOST_ERROR( "net " << run.m_net << " fan turns " << turn * 180.0 / M_PI
                                            << " degrees where two pieces meet at "
                                            << strokes[k].m_seg.A );
                    }
                }
            }

            for( int k = 1; k + 1 < line.PointCount(); k++ )
            {
                const VECTOR2D a( line.CPoint( k - 1 ) );
                const VECTOR2D b( line.CPoint( k ) );
                const VECTOR2D c( line.CPoint( k + 1 ) );
                const double   twiceArea = std::abs( ( b - a ).x * ( c - a ).y
                                                 - ( b - a ).y * ( c - a ).x );
                const double   lengths = ( b - a ).EuclideanNorm() * ( c - b ).EuclideanNorm()
                                         * ( c - a ).EuclideanNorm();
                const double   through = twiceArea < 1e-9 ? std::numeric_limits<double>::max()
                                                          : lengths / ( 2.0 * twiceArea );
                const double   turn = turnAt( line, k );

                tightest = std::min( tightest, through );
                sharpest = std::max( sharpest, turn );

                if( ( through < 0.95 * radius || turn > 1.3 * step ) && problems++ < 5 )
                {
                    BOOST_ERROR( "net " << run.m_net << " fan bends at " << line.CPoint( k )
                                        << ": radius " << through << " (least " << radius
                                        << "), turn " << turn * 180.0 / M_PI << " degrees" );

                    std::ostringstream pts;

                    for( int q = 0; q < line.PointCount(); q++ )
                        pts << line.CPoint( q ) << " ";

                    BOOST_TEST_MESSAGE( "  its line: " << pts.str() );
                }
            }

            if( how != BUNDLE::FAN_HOW::STRAIGHT )
                continue;

            // Tangent where it meets the body: the body's track on the same layer next to it
            const bool                    bodyAfter = atStart;
            const size_t                  j = bodyAfter ? i + 1 : i - 1;
            const BUNDLE::PIECE*          body = j < pieces.size() ? &pieces[j] : nullptr;
            const BUNDLE::PAD_END*        pad = padOf( atStart ? aStarts : aEnds, run.m_net );

            if( body && body->m_kind == BUNDLE::PIECE_KIND::TRACK && !body->m_fan )
            {
                const SHAPE_LINE_CHAIN& b = body->m_line;
                const VECTOR2D fanDir = bodyAfter
                                ? unitOf( line.CLastPoint() - line.CPoint( line.PointCount() - 2 ) )
                                : unitOf( line.CPoint( 1 ) - line.CPoint( 0 ) );
                const VECTOR2D bodyDir = bodyAfter ? unitOf( b.CPoint( 1 ) - b.CPoint( 0 ) )
                                                   : unitOf( b.CLastPoint()
                                                             - b.CPoint( b.PointCount() - 2 ) );
                const double join = angleBetween( fanDir, bodyDir );

                worstJoin = std::max( worstJoin, join );

                if( join > step && problems++ < 5 )
                {
                    BOOST_ERROR( "net " << run.m_net << " fan meets its lane at "
                                        << join * 180.0 / M_PI << " degrees" );
                }
            }

            // Tangent where it meets the pad: along the pad's way out
            if( pad )
            {
                const VECTOR2D out = outOf( aBundle, !atStart );
                const VECTOR2I end = atStart ? line.CPoint( 0 ) : line.CLastPoint();
                const VECTOR2I before = atStart ? line.CPoint( 1 )
                                                : line.CPoint( line.PointCount() - 2 );
                const VECTOR2D exit = PNS::BRAID_FAN::ExitOf(
                        *pad, VECTOR2D( atStart ? aBundle.RoundedSpine().front()
                                                : aBundle.RoundedSpine().back() )
                                      - VECTOR2D( pad->m_pos ),
                        out );
                const double join = angleBetween( unitOf( before - end ), exit );

                BOOST_CHECK( end == pad->m_pos );
                worstJoin = std::max( worstJoin, join );

                if( join > step && problems++ < 5 )
                {
                    BOOST_ERROR( "net " << run.m_net << " fan leaves its pad at "
                                        << join * 180.0 / M_PI << " degrees to its way out" );
                }
            }
        }
    }

    BOOST_CHECK_EQUAL( problems, 0 );
    BOOST_TEST_MESSAGE( "curves: tightest bend " << tightest / 1e6 << " mm (least " << radius / 1e6
                        << "), sharpest vertex " << sharpest * 180.0 / M_PI
                        << " degrees, worst join " << worstJoin * 180.0 / M_PI << " degrees" );
}


/**
 * The fans' own promises: aGaps nets left out in all (each one stopping at its lane's end); in
 * the staircase style every piece made by the construction (STRAIGHT) along a board axis or a
 * diagonal, as KiCad boards look, when the spine's ends and the pads are on the axes; in the
 * curved style checkCurves().  Returns how many ends were made by the construction.
 */
int checkFans( const BUNDLE& aBundle, int aGaps = 0, STYLE aStyle = STYLE::STAIRCASE,
               const std::vector<BUNDLE::PAD_END>* aStarts = nullptr,
               const std::vector<BUNDLE::PAD_END>* aEnds = nullptr )
{
    BOOST_CHECK_EQUAL( (int) aBundle.FanGaps().size(), aGaps );

    int straight = 0;

    for( const BUNDLE::FAN_GAP& gap : aBundle.FanGaps() )
    {
        BOOST_TEST_MESSAGE( "left out: net " << gap.m_net << " at the "
                                             << ( gap.m_atEnd ? "end" : "start" ) );
    }

    for( const BUNDLE::RUN& run : aBundle.Runs() )
    {
        straight += ( run.m_startFan == BUNDLE::FAN_HOW::STRAIGHT )
                    + ( run.m_endFan == BUNDLE::FAN_HOW::STRAIGHT );

        if( aStyle == STYLE::CURVED )
            continue;

        for( size_t i = 0; i < run.m_pieces.size(); i++ )
        {
            const BUNDLE::PIECE& piece = run.m_pieces[i];

            if( !piece.m_fan || piece.m_kind != BUNDLE::PIECE_KIND::TRACK )
                continue;

            const bool atStart = std::none_of( run.m_pieces.begin(), run.m_pieces.begin() + i,
                                               []( const BUNDLE::PIECE& aP )
                                               {
                                                   return !aP.m_fan;
                                               } );
            const bool built = ( atStart ? run.m_startFan : run.m_endFan )
                               == BUNDLE::FAN_HOW::STRAIGHT;

            if( !built )
                continue;

            for( int k = 0; k < piece.m_line.SegmentCount(); k++ )
            {
                const VECTOR2I d = piece.m_line.CSegment( k ).B - piece.m_line.CSegment( k ).A;
                const bool     octilinear = std::abs( d.x ) <= 2 || std::abs( d.y ) <= 2
                                        || std::abs( std::abs( d.x ) - std::abs( d.y ) ) <= 2;

                BOOST_CHECK_MESSAGE( octilinear, "net " << run.m_net << " fan segment "
                                                        << piece.m_line.CSegment( k )
                                                        << " is not at a multiple of 45 degrees" );
            }
        }
    }

    if( aStyle == STYLE::CURVED && aStarts && aEnds )
        checkCurves( aBundle, styleParams( aStyle ), *aStarts, *aEnds );

    BOOST_TEST_MESSAGE( styleName( aStyle ) << " fans: " << straight << " of "
                        << 2 * aBundle.Runs().size() << " ends by the construction, "
                        << aBundle.FanHops() << " hops, " << aBundle.ViasSaved()
                        << " vias saved; body cut back " << aBundle.TrimStart() / 1e6 << " / "
                        << aBundle.TrimEnd() / 1e6 << " mm" );
    return straight;
}


/// A straight 60 mm spine with a column of 2.4 x 1.2 mm pads 3 mm before it and after it.
struct ROW_CASE
{
    std::vector<VECTOR2I>        m_spine = { VECTOR2I( 0, 0 ), VECTOR2I( mm( 60 ), 0 ) };
    std::vector<BUNDLE::PAD_END> m_starts;
    std::vector<BUNDLE::PAD_END> m_ends;

    ROW_CASE( const std::vector<int>& aStart, const std::vector<int>& aEnd, double aPitch = 2.54,
              double aStartOffset = 0.0 )
    {
        const double half = ( aStart.size() - 1 ) / 2.0 * aPitch;

        m_starts = padRow( VECTOR2D( -3, aStartOffset - half ), VECTOR2D( 0, 1 ), aPitch, aStart,
                           VECTOR2D( 2.4, 1.2 ) );
        m_ends = padRow( VECTOR2D( 63, -half ), VECTOR2D( 0, 1 ), aPitch, aEnd,
                         VECTOR2D( 2.4, 1.2 ) );
    }
};

} // namespace


/**
 * Hero finding 9 (g474 jobs/05, dbga2..4: SWCLK to H1.6 beside SWDIO's H1.4): two end pads of
 * one row, one behind the other along the spine's end and to one side of it, tie across the
 * spine, and the tie went the start's way: the net to the further pad could then take the lane
 * on the pads' side, its fan passing over the nearer pad, and the other net found no way in.
 * Such a pair is not side by side: the nearer pad's net takes the lane on the pads' side,
 * whatever the start's order.  Both nets connect, for either start order, on either side.
 */
BOOST_AUTO_TEST_CASE( FanReachesBothPadsOfARow )
{
    for( double side : { 1.0, -1.0 } )
    {
        for( bool swapped : { false, true } )
        {
            BOOST_TEST_CONTEXT( "side " << side << ( swapped ? ", swapped" : "" ) )
            {
                std::vector<VECTOR2I> spine = { VECTOR2I( 0, 0 ), VECTOR2I( mm( 30 ), 0 ) };
                std::vector<BUNDLE::PAD_END> starts =
                        padRow( VECTOR2D( -3, -0.635 ), VECTOR2D( 0, 1 ), 1.27, { 0, 1 },
                                VECTOR2D( 2.0, 0.6 ) );

                // The row across the spine's end, beside it: tall pads 1.27 mm apart
                std::vector<BUNDLE::PAD_END> ends =
                        padRow( VECTOR2D( 31.5, 2.5 * side ), VECTOR2D( 1, 0 ), 1.27,
                                swapped ? std::vector<int>{ 1, 0 } : std::vector<int>{ 0, 1 },
                                VECTOR2D( 0.6, 2.0 ) );

                BUNDLE bundle( starts, ends, spine, params() );

                BOOST_REQUIRE( bundle.IsValid() );
                BOOST_TEST_MESSAGE( "gaps " << bundle.FanGaps().size() );
                BOOST_CHECK( bundle.FanGaps().empty() );

                for( const BUNDLE::RUN& run : bundle.Runs() )
                    BOOST_CHECK( run.m_endFan != BUNDLE::FAN_HOW::NONE );
            }
        }
    }
}


/**
 * Milestone 8: a pad row straight on to the bundle at both ends, the pads 2.54 mm apart, wider
 * than the lanes.  The spine ends 3 mm from the pads, too close for a fan: the body is cut
 * back.  Every net leaves its pad along its long axis and runs into its lane: curved, the lanes
 * opening toward the pads as a delta; staircase, one 45 degree turn each.  Nothing comes closer
 * than the spacing, to each other or to the pads.  Both styles, as every fan case.
 */
BOOST_AUTO_TEST_CASE( FanStraightOnPadRow )
{
    for( STYLE style : STYLES )
    {
        BOOST_TEST_CONTEXT( styleName( style ) )
        {
            ROW_CASE c( { 0, 1, 2, 3, 4, 5, 6, 7 }, { 2, 0, 1, 5, 7, 3, 6, 4 } );
            BUNDLE   bundle( c.m_starts, c.m_ends, c.m_spine, styleParams( style ) );

            checkBundle( bundle, c.m_starts, c.m_ends, styleParams( style ) );
            picture( bundle, nullptr, std::string( "_" ) + styleName( style ) );

            BOOST_CHECK_GT( bundle.TrimStart(), 0.0 );
            BOOST_CHECK_GT( bundle.TrimEnd(), 0.0 );
            BOOST_CHECK_EQUAL( checkFans( bundle, 0, style, &c.m_starts, &c.m_ends ), 16 );

            // The body starts clear of the pads' faces by more than the outermost net's way
            // across
            BOOST_CHECK_GT( bundle.RoundedSpine().front().x,
                            mm( -3 + 1.2 ) + mm( 2.54 * 3.5 ) - bundle.HalfWidth() );
        }
    }
}


/**
 * The pad row off to one side of the spine: every net turns the same way.  Curved, they turn
 * together on concentric curves and spread to the pads' pitch; staircase, in a staircase.
 */
BOOST_AUTO_TEST_CASE( FanOffsetPadRow )
{
    for( STYLE style : STYLES )
    {
        BOOST_TEST_CONTEXT( styleName( style ) )
        {
            ROW_CASE c( { 0, 1, 2, 3, 4, 5 }, { 0, 1, 2, 3, 4, 5 }, 2.54, 9.0 );
            BUNDLE   bundle( c.m_starts, c.m_ends, c.m_spine, styleParams( style ) );

            checkBundle( bundle, c.m_starts, c.m_ends, styleParams( style ) );
            picture( bundle, nullptr, std::string( "_" ) + styleName( style ) );
            BOOST_CHECK_EQUAL( checkFans( bundle, 0, style, &c.m_starts, &c.m_ends ), 12 );
        }
    }
}


/**
 * A short jog just before the end pads (problem 3 of the robustness round): the last stretch is
 * shorter than the fan needs and the one before it turns.  The body ends earlier, before the
 * jog, and the fan follows on to the pads from there: no FAN_ROOM, every pad reached, nothing
 * closer than the spacing.  At the start too, mirrored.
 */
BOOST_AUTO_TEST_CASE( FanRoomPastShortJog )
{
    for( STYLE style : STYLES )
    {
        BOOST_TEST_CONTEXT( styleName( style ) )
        {
            ROW_CASE c( { 0, 1, 2, 3, 4, 5, 6, 7 }, { 2, 0, 1, 5, 7, 3, 6, 4 } );

            c.m_spine = { VECTOR2I( mm( 1 ), mm( 1.5 ) ), VECTOR2I( mm( 4 ), mm( 1.5 ) ),
                          VECTOR2I( mm( 8 ), 0 ), VECTOR2I( mm( 50 ), 0 ),
                          VECTOR2I( mm( 54 ), mm( -2 ) ), VECTOR2I( mm( 59 ), mm( -2 ) ) };

            BUNDLE bundle( c.m_starts, c.m_ends, c.m_spine, styleParams( style ) );

            checkBundle( bundle, c.m_starts, c.m_ends, styleParams( style ) );
            picture( bundle, nullptr, std::string( "_" ) + styleName( style ) );

            for( const BUNDLE::PROBLEM& problem : bundle.Problems() )
                BOOST_CHECK( problem.m_kind != BUNDLE::PROBLEM_KIND::FAN_ROOM );

            BOOST_CHECK( bundle.Fits() );

            // Cut back past the jogs at both ends
            BOOST_CHECK_GT( bundle.TrimStart(), mm( 3 ) );
            BOOST_CHECK_GT( bundle.TrimEnd(), mm( 5 ) );
            checkFans( bundle, 0, style, &c.m_starts, &c.m_ends );
        }
    }
}


/**
 * The worst a track's chords stray from the curve they stand for, in IU, per kind of piece: at
 * each vertex where the track turns gently (a curve, not a corner) between chords of like length
 * (not where a curve meets a straight), the circle through it and its neighbours, and the
 * sagitta of the chord after it on that circle.
 */
std::pair<double, double> worstSagitta( const BUNDLE& aBundle, double aCornerTurn )
{
    double worst[2] = { 0.0, 0.0 };

    for( const BUNDLE::RUN& run : aBundle.Runs() )
    {
        for( const BUNDLE::PIECE& piece : run.m_pieces )
        {
            if( piece.m_kind != BUNDLE::PIECE_KIND::TRACK )
                continue;

            const SHAPE_LINE_CHAIN& line = piece.m_line;

            for( int k = 1; k + 1 < line.PointCount(); k++ )
            {
                const VECTOR2D a( line.CPoint( k - 1 ) );
                const VECTOR2D b( line.CPoint( k ) );
                const VECTOR2D c( line.CPoint( k + 1 ) );
                const double   turn = angleBetween( b - a, c - b );

                // A corner, or straight through
                if( turn > aCornerTurn || turn < 1e-4 )
                    continue;

                // Where a curve meets a straight the chords either side differ in length: the
                // circle through them is no curve's
                const double in = ( b - a ).EuclideanNorm();
                const double out = ( c - b ).EuclideanNorm();

                if( std::max( in, out ) > 3.0 * std::min( in, out ) )
                    continue;

                const double twice = std::abs( ( b - a ).Cross( c - a ) );
                const double r = ( b - a ).EuclideanNorm() * ( c - b ).EuclideanNorm()
                                 * ( c - a ).EuclideanNorm() / twice;
                const double chord = ( c - b ).EuclideanNorm();

                if( chord >= 2.0 * r )
                    continue;

                const double sagitta = r - std::sqrt( r * r - chord * chord / 4.0 );
                double&      w = worst[piece.m_fan ? 1 : 0];

                w = std::max( w, sagitta );
            }
        }
    }

    return { worst[0], worst[1] };
}


/**
 * Curves drawn by chord error (problem 4 of the robustness round): a bent spine, a stage (its
 * lanes' motion and the spreads' ramps), the body's corner, and curved fans at both ends.  Every
 * chord on a curve stays within twice the chord error of the curve through its neighbours (twice:
 * the three-point circle only approximates a ramp's or a fan's curve), give or take the grid.
 * Before, chords turned up to 10 degrees each: on the body's corner that was some 20
 * micrometres off the arc, on a ramp a tenth of a millimetre.
 */
BOOST_AUTO_TEST_CASE( CurvesWithinChordError )
{
    ROW_CASE c( { 0, 1, 2, 3, 4, 5, 6, 7 }, { 2, 0, 1, 5, 7, 3, 6, 4 } );

    c.m_spine = { VECTOR2I( 0, 0 ), VECTOR2I( mm( 25 ), 0 ), VECTOR2I( mm( 45 ), mm( 20 ) ),
                  VECTOR2I( mm( 60 ), mm( 20 ) ) };

    for( BUNDLE::PAD_END& pad : c.m_ends )
        pad.m_pos.y += mm( 20 );

    const BUNDLE::PARAMS p = styleParams( STYLE::CURVED );
    BUNDLE               bundle( c.m_starts, c.m_ends, c.m_spine, p );

    checkBundle( bundle, c.m_starts, c.m_ends, p );
    picture( bundle );
    BOOST_REQUIRE( !bundle.Windows().empty() );
    BOOST_REQUIRE( !bundle.Spreads().empty() );

    const auto [body, fans] = worstSagitta( bundle, 1.5 * p.m_fan.m_arcStep );
    // Twice the default chord error (3 um), and a micron for the grid
    const double allowed = 2.0 * 3000.0 + 1000.0;

    BOOST_TEST_MESSAGE( "worst chord off its curve: " << body / 1000.0 << " um in the body, "
                        << fans / 1000.0 << " um in the fans (allowed " << allowed / 1000.0
                        << ")" );
    BOOST_CHECK_LE( body, allowed );
    BOOST_CHECK_LE( fans, allowed );
}


/// Pads denser than the lanes (the lanes at via pitch, a reversal): the nets fan out to them.
BOOST_AUTO_TEST_CASE( FanDensePads )
{
    for( STYLE style : STYLES )
    {
        BOOST_TEST_CONTEXT( styleName( style ) )
        {
            ROW_CASE c( { 0, 1, 2, 3, 4, 5 }, { 5, 4, 3, 2, 1, 0 }, 0.5 );

            for( BUNDLE::PAD_END& pad : c.m_starts )
                pad.m_size = VECTOR2I( mm( 1.0 ), mm( 0.25 ) );

            for( BUNDLE::PAD_END& pad : c.m_ends )
                pad.m_size = VECTOR2I( mm( 1.0 ), mm( 0.25 ) );

            BUNDLE bundle( c.m_starts, c.m_ends, c.m_spine, styleParams( style ) );

            BOOST_CHECK_GT( bundle.Pitch(), mm( 0.5 ) );
            checkBundle( bundle, c.m_starts, c.m_ends, styleParams( style ),
                         bundle.Plan()->ViaCount() );
            picture( bundle, nullptr, std::string( "_" ) + styleName( style ) );
            BOOST_CHECK_EQUAL( checkFans( bundle, 0, style, &c.m_starts, &c.m_ends ), 12 );
        }
    }
}


/// Pads far sparser than the lanes: a wide delta (curved), long diagonals (staircase).
BOOST_AUTO_TEST_CASE( FanSparsePads )
{
    for( STYLE style : STYLES )
    {
        BOOST_TEST_CONTEXT( styleName( style ) )
        {
            ROW_CASE c( { 0, 1, 2, 3 }, { 0, 1, 2, 3 }, 5.0 );
            BUNDLE   bundle( c.m_starts, c.m_ends, c.m_spine, styleParams( style ) );

            checkBundle( bundle, c.m_starts, c.m_ends, styleParams( style ) );
            picture( bundle, nullptr, std::string( "_" ) + styleName( style ) );
            BOOST_CHECK_EQUAL( checkFans( bundle, 0, style, &c.m_starts, &c.m_ends ), 8 );
        }
    }
}


/**
 * An oblique approach: the spine leaves the start row at 45 degrees.  The fans still reach every
 * pad, clear of each other and of the pads; curved, the nets turn together from the body's way
 * into the pads' and spread as they go.
 */
BOOST_AUTO_TEST_CASE( FanObliqueApproach )
{
    for( STYLE style : STYLES )
    {
        BOOST_TEST_CONTEXT( styleName( style ) )
        {
            ROW_CASE c( { 0, 1, 2, 3, 4, 5 }, { 0, 1, 2, 3, 4, 5 } );

            c.m_spine = { VECTOR2I( 0, 0 ), VECTOR2I( mm( 20 ), mm( 20 ) ),
                          VECTOR2I( mm( 60 ), mm( 20 ) ) };

            for( BUNDLE::PAD_END& pad : c.m_ends )
                pad.m_pos.y += mm( 20 );

            BUNDLE bundle( c.m_starts, c.m_ends, c.m_spine, styleParams( style ) );

            checkBundle( bundle, c.m_starts, c.m_ends, styleParams( style ) );
            picture( bundle, nullptr, std::string( "_" ) + styleName( style ) );
            checkFans( bundle, 0, style, &c.m_starts, &c.m_ends );
        }
    }
}


/**
 * The spine's end among the end pads: the body never runs over a pad; it is cut back until it
 * is clear of them with room for the fan.
 */
BOOST_AUTO_TEST_CASE( FanSpineEndAmongPads )
{
    for( STYLE style : STYLES )
    {
        BOOST_TEST_CONTEXT( styleName( style ) )
        {
            ROW_CASE c( { 0, 1, 2, 3, 4, 5 }, { 0, 1, 2, 3, 4, 5 } );

            c.m_spine.back() = VECTOR2I( mm( 63 ), 0 );

            BUNDLE bundle( c.m_starts, c.m_ends, c.m_spine, styleParams( style ) );

            checkBundle( bundle, c.m_starts, c.m_ends, styleParams( style ) );
            picture( bundle, nullptr, std::string( "_" ) + styleName( style ) );
            BOOST_CHECK_GT( bundle.TrimEnd(), mm( 3 ) );
            checkFans( bundle, 0, style, &c.m_starts, &c.m_ends );
        }
    }
}


/// The point half way along a chain.
static VECTOR2I halfWay( const SHAPE_LINE_CHAIN& aLine )
{
    const double half = aLine.Length() / 2.0;
    double       run = 0.0;

    for( int k = 0; k < aLine.SegmentCount(); k++ )
    {
        const SEG    seg = aLine.CSegment( k );
        const double len = seg.Length();

        if( run + len >= half && len > 0 )
            return seg.A + ( seg.B - seg.A ) * ( ( half - run ) / len );

        run += len;
    }

    return aLine.CLastPoint();
}


/**
 * Something in a fan's way: a hole (copper on both layers) half way along one net's piece (the
 * outermost start net's).  That piece takes another shape (or stagger) around it; the rest keep
 * theirs.
 */
BOOST_AUTO_TEST_CASE( FanAroundObstacle )
{
    for( STYLE style : STYLES )
    {
        BOOST_TEST_CONTEXT( styleName( style ) )
        {
            ROW_CASE c( { 0, 1, 2, 3, 4, 5 }, { 0, 1, 2, 3, 4, 5 } );
            BUNDLE   clear( c.m_starts, c.m_ends, c.m_spine, styleParams( style ) );

            const BUNDLE::RUN* run = clear.RunOf( 0 );
            BOOST_REQUIRE( run && run->m_pieces.front().m_fan );

            const SHAPE_LINE_CHAIN& line = run->m_pieces.front().m_line;
            BOOST_REQUIRE_GE( line.SegmentCount(), 2 );

            OBSTACLES obstacles;
            obstacles.m_params = styleParams( style );
            obstacles.m_holes.push_back( { halfWay( line ), mm( 0.4 ) } );

            BUNDLE bundle( c.m_starts, c.m_ends, c.m_spine, obstacles.Params() );

            checkBundle( bundle, c.m_starts, c.m_ends, styleParams( style ) );
            checkObstacles( bundle, obstacles );
            picture( bundle, &obstacles, std::string( "_" ) + styleName( style ) );
            checkFans( bundle, 0, style, &c.m_starts, &c.m_ends );

            BOOST_CHECK( bundle.RunOf( 0 )->m_startFan != BUNDLE::FAN_HOW::NONE );
            BOOST_CHECK( bundle.RunOf( 0 )->m_pieces.front().m_line.CPoints() != line.CPoints() );
        }
    }
}


/**
 * A pad walled in on both layers: no fan piece reaches it.  That net is left out at that end,
 * its copper stopping at its lane's end, nothing drawn through the wall; the rest are made.
 */
BOOST_AUTO_TEST_CASE( FanLeftOutWhenWalledIn )
{
    for( STYLE style : STYLES )
    {
        BOOST_TEST_CONTEXT( styleName( style ) )
        {
            ROW_CASE c( { 0, 1, 2, 3 }, { 0, 1, 2, 3 } );

            // A ring of holes around the start pad of net 0, too tight for a track between them
            OBSTACLES      obstacles;
            const VECTOR2I centre = c.m_starts.front().m_pos;

            obstacles.m_params = styleParams( style );

            for( int k = 0; k < 24; k++ )
            {
                const double a = 2.0 * M_PI * k / 24;
                obstacles.m_holes.push_back(
                        { centre + VECTOR2I( KiROUND( mm( 1.8 ) * std::cos( a ) ),
                                             KiROUND( mm( 1.0 ) * std::sin( a ) ) ),
                          mm( 0.4 ) } );
            }

            BUNDLE bundle( c.m_starts, c.m_ends, c.m_spine, obstacles.Params() );

            checkBundle( bundle, c.m_starts, c.m_ends, styleParams( style ) );
            checkObstacles( bundle, obstacles );
            picture( bundle, &obstacles, std::string( "_" ) + styleName( style ) );
            checkFans( bundle, 1, style, &c.m_starts, &c.m_ends );

            BOOST_REQUIRE_EQUAL( bundle.FanGaps().size(), 1 );
            BOOST_CHECK_EQUAL( bundle.FanGaps().front().m_net, 0 );
            BOOST_CHECK( !bundle.FanGaps().front().m_atEnd );
            BOOST_CHECK( bundle.RunOf( 0 )->m_pieces.front().m_line.CPoint( 0 )
                         == bundle.RunOf( 0 )->m_bodyStart );
        }
    }
}


/**
 * A reversal onto through-hole pads: the net of the last stage stays on the back layer down to
 * its pad, saving its last via, as BRAID_PLAN::ViaCount() counts it.
 */
BOOST_AUTO_TEST_CASE( FanStaysDownOnThroughHole )
{
    for( STYLE style : STYLES )
    {
        BOOST_TEST_CONTEXT( styleName( style ) )
        {
            ROW_CASE c( { 0, 1, 2, 3, 4, 5 }, { 5, 4, 3, 2, 1, 0 } );

            std::set<int> all;

            for( BUNDLE::PAD_END& pad : c.m_ends )
            {
                pad.m_size = VECTOR2I( mm( 1.7 ), mm( 1.7 ) );
                pad.m_round = true;
                pad.m_onBack = true;
                all.insert( pad.m_net );
            }

            BUNDLE bundle( c.m_starts, c.m_ends, c.m_spine, styleParams( style ) );

            checkBundle( bundle, c.m_starts, c.m_ends, styleParams( style ),
                         bundle.Plan()->ViaCount( all ) );
            picture( bundle, nullptr, std::string( "_" ) + styleName( style ) );
            checkFans( bundle, 0, style, &c.m_starts, &c.m_ends );

            BOOST_CHECK_EQUAL( bundle.ViasSaved(), 1 );
            BOOST_CHECK_EQUAL( bundle.ViaCount(), bundle.Plan()->ViaCount() - 1 );
        }
    }
}


/**
 * End pads on the back layer only: each net ends there through a via near its pad, a short
 * piece on the back layer into it.
 */
BOOST_AUTO_TEST_CASE( FanHopsToBackOnlyPads )
{
    for( STYLE style : STYLES )
    {
        BOOST_TEST_CONTEXT( styleName( style ) )
        {
            ROW_CASE c( { 0, 1, 2 }, { 0, 1, 2 } );

            for( BUNDLE::PAD_END& pad : c.m_ends )
            {
                pad.m_onFront = false;
                pad.m_onBack = true;
            }

            BUNDLE bundle( c.m_starts, c.m_ends, c.m_spine, styleParams( style ) );

            checkBundle( bundle, c.m_starts, c.m_ends, styleParams( style ), 3 );
            picture( bundle, nullptr, std::string( "_" ) + styleName( style ) );
            checkFans( bundle, 0, style, &c.m_starts, &c.m_ends );

            BOOST_CHECK_EQUAL( bundle.FanHops(), 3 );

            for( const BUNDLE::RUN& run : bundle.Runs() )
            {
                BOOST_CHECK( run.m_endFan == BUNDLE::FAN_HOW::HOP );

                // The via near the pad: within a via and a track of its edge
                const BUNDLE::PIECE& via = run.m_pieces[run.m_pieces.size() - 2];
                BOOST_REQUIRE( via.m_kind == BUNDLE::PIECE_KIND::VIA );
                BOOST_CHECK_LT( ( via.m_pos - run.m_endPad ).EuclideanNorm(), mm( 1.2 + 1.0 ) );
            }
        }
    }
}


/**
 * The placer end to end: four pads of MCIO1 selected, a spine towards IN1 over the board's
 * carpet of stitching vias.  The bundle cannot pass it: the blocked stretches are marked, and
 * accepting is refused, with the reason, while editing goes on.  Nothing is committed.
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


BOOST_FIXTURE_TEST_CASE( PlacerRefusesBlockedBundle, BRAID_BUNDLE_FIXTURE )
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
    BOOST_CHECK_EQUAL( bundle->Runs().size(), 4 );

    // Since milestone 4 the bundle reads the board, and this spine runs over its carpet of
    // stitching vias: copper on both layers nearly all the way.  The bundle says so instead of
    // pretending; its own geometry (the corner) still holds.
    BOOST_CHECK( !bundle->Fits() );

    int both = 0;

    for( const PNS::BRAID_BUNDLE::PROBLEM& problem : bundle->Problems() )
    {
        BOOST_CHECK( problem.m_kind != PNS::BRAID_BUNDLE::PROBLEM_KIND::CORNER );

        if( problem.m_kind == PNS::BRAID_BUNDLE::PROBLEM_KIND::BLOCKED_BOTH )
            both++;
    }

    BOOST_CHECK_GT( both, 0 );
    BOOST_CHECK_GT( bundle->ViaCount(), 0 );
    BOOST_CHECK_GT( placer->Traces().Size(), 4 );

    // The lanes through each stretch blocked on both layers are marked as colliding
    BOOST_CHECK_EQUAL( placer->Marks().size(), both * bundle->Runs().size() );

    for( const PNS::LINE& mark : placer->Marks() )
        BOOST_CHECK( mark.Marker() & PNS::MK_VIOLATION );

    // A double-click finishes drawing on the last fixed vertex and starts editing, committing
    // nothing; accepting (Enter) is refused, the reason said, and editing goes on
    BOOST_CHECK( !m_router.FixRoute( spine.back(), nullptr, true, false ) );
    BOOST_CHECK( placer->IsEditing() );
    BOOST_CHECK_EQUAL( m_iface.m_commits, 0 );

    BOOST_CHECK_GT( placer->BodyCollisions(), 0 );
    BOOST_CHECK( !placer->CommitRefusal().IsEmpty() );
    BOOST_TEST_MESSAGE( "refusal: " << placer->CommitRefusal() );
    BOOST_CHECK( !m_router.FixRoute( spine.back(), nullptr, true, false ) );
    BOOST_CHECK( placer->IsEditing() );
    BOOST_CHECK_EQUAL( m_iface.m_commits, 0 );

    bool said = false;

    for( const auto& [label, text] : placer->Status( true ) )
    {
        BOOST_TEST_MESSAGE( "status " << label << ": " << text );
        said |= label == wxT( "Accept" );
    }

    BOOST_CHECK( said );

    // The counted body collisions are marked too.  (The bundle on show may have been built
    // again since: its lanes counted afresh.)
    BOOST_REQUIRE( placer->Bundle() );
    BOOST_CHECK_GT( placer->Marks().size(), both * placer->Bundle()->Runs().size() );

    bundle = placer->Bundle();
    BOOST_REQUIRE( bundle );

    BOOST_TEST_MESSAGE( "milestone 3 spine on the live board: " << placer->Collisions()
                        << " collisions, " << placer->BodyCollisions() << " in the body; "
                        << bundle->Problems().size() << " problems" );

    for( const PNS::BRAID_BUNDLE::PROBLEM& problem : bundle->Problems() )
    {
        BOOST_TEST_MESSAGE( "problem: " << PNS::BRAID_BUNDLE::ProblemName( problem.m_kind )
                            << " at " << problem.m_s0 << " .. " << problem.m_s1 );
    }

    if( BRAID_QA::SVG::Enabled() )
    {
        BRAID_QA::SVG svg( "PnsBraidBundle_PlacerRefusesBlockedBundle" );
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
        BRAID_QA::DrawBundle( svg, *bundle, front, back, m_router.Sizes().TrackWidth(),
                              m_router.Sizes().ViaDiameter(), m_router.Sizes().ViaDrill(),
                              pcbIUScale.mmToIU( 0.4 ) );
        BOOST_CHECK( svg.Write() );
    }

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

    // Editing still works: the spine can be moved, and the bundle follows
    const std::vector<VECTOR2I> rounded = bundle->RoundedSpine();

    BOOST_CHECK( placer->MoveSpineVertex( 2, spine[1] + VECTOR2I( pcbIUScale.mmToIU( 1 ), 0 ) ) );
    BOOST_REQUIRE( placer->Bundle() );
    BOOST_CHECK( placer->Bundle()->RoundedSpine() != rounded );
    BOOST_CHECK( placer->IsEditing() );

    // Leaving the router commits nothing that collides either
    m_router.CommitRouting();
    m_router.StopRouting();

    BOOST_CHECK_EQUAL( m_iface.m_commits, 0 );
    BOOST_CHECK_EQUAL( m_iface.m_added, 0 );
}


/*
 * Lane spacing: the lanes stand at the track pitch where no via is near, at the via pitch
 * around every place vias stand, and spread and close on straights in between.
 */

/// The bundle's width at arclength aS, by its lanes there: the outermost two's distance plus a
/// track width.
double copperWidthAt( const BUNDLE& aBundle, double aS )
{
    double widest = 0.0;

    for( const BUNDLE::RUN& a : aBundle.Runs() )
    {
        for( const BUNDLE::RUN& b : aBundle.Runs() )
        {
            const VECTOR2I d = aBundle.LanePoint( a.m_net, aS ) - aBundle.LanePoint( b.m_net, aS );
            widest = std::max( widest, (double) d.EuclideanNorm() );
        }
    }

    return widest + params().m_trackWidth;
}


/// The middle of the longest stretch of the body no spread reaches.
double plainStretch( const BUNDLE& aBundle )
{
    double from = 0.0;
    double best = -1.0;
    double at = -1.0;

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

    for( const BUNDLE::SPREAD& z : aBundle.Spreads() )
    {
        gap( from, z.m_in );
        from = z.m_out;
    }

    gap( from, aBundle.Length() );
    return at;
}


/**
 * The widths the lane spacing promises: on a plain stretch, (N - 1) track pitches and a track
 * width; at every window, (N - 1) via pitches and a track width.  Reported.
 */
void checkWidths( const BUNDLE& aBundle, int aGap = 0 )
{
    const int    gap = std::max( aGap, params().m_clearance );
    const int    lanes = (int) aBundle.Runs().size();
    const double trackPitch = params().m_trackWidth + gap + 10;
    const double viaPitch = std::max( params().m_viaDiameter + params().m_clearance,
                                      params().m_trackWidth + gap ) + 10;
    const double plain = plainStretch( aBundle );

    BOOST_REQUIRE_GE( plain, 0.0 );
    BOOST_CHECK_EQUAL( aBundle.TightPitch(), trackPitch );
    BOOST_CHECK_CLOSE_FRACTION( aBundle.PitchAt( plain ), trackPitch, 1e-9 );
    BOOST_CHECK_LE( std::abs( copperWidthAt( aBundle, plain )
                              - ( ( lanes - 1 ) * trackPitch + params().m_trackWidth ) ),
                    2.0 );

    BOOST_TEST_MESSAGE( "width on a plain stretch (s " << plain / 1e6 << " mm) "
                        << copperWidthAt( aBundle, plain ) / 1e6 << " mm, "
                        << aBundle.Spreads().size() << " spreads, ramp "
                        << aBundle.RampLength() / 1e6 << " mm" );

    for( const BUNDLE::WINDOW& w : aBundle.Windows() )
    {
        for( double s : { w.m_s0, ( w.m_s0 + w.m_s1 ) / 2.0, w.m_s1 } )
            BOOST_CHECK_CLOSE_FRACTION( aBundle.PitchAt( s ), viaPitch, 1e-9 );

        BOOST_TEST_MESSAGE( "width at stage " << w.m_stage << " ("
                            << w.m_s0 / 1e6 << " .. " << w.m_s1 / 1e6 << " mm) "
                            << copperWidthAt( aBundle, w.m_s0 ) / 1e6 << " mm" );
    }

    for( const BUNDLE::SPAN& under : aBundle.Underpasses() )
    {
        for( double s : { under.m_s0, under.m_s1 } )
            BOOST_CHECK_CLOSE_FRACTION( aBundle.PitchAt( s ), viaPitch, 1e-9 );

        BOOST_TEST_MESSAGE( "width at underpass rows " << under.m_s0 / 1e6 << ", "
                            << under.m_s1 / 1e6 << " mm: "
                            << copperWidthAt( aBundle, under.m_s0 ) / 1e6 << " mm" );
    }

    // Every via of the body stands where the lanes are spread
    for( const BUNDLE::RUN& run : aBundle.Runs() )
    {
        for( const BUNDLE::PIECE& piece : run.m_pieces )
        {
            if( piece.m_kind == BUNDLE::PIECE_KIND::VIA && !piece.m_fan )
            {
                BOOST_CHECK_CLOSE_FRACTION( aBundle.PitchAt( aBundle.ArclengthAt( piece.m_pos ) ),
                                            viaPitch, 1e-9 );
            }
        }
    }
}


BOOST_AUTO_TEST_CASE( PitchIdentityUnchanged )
{
    // No via anywhere: the track pitch throughout, the same copper as at one pitch
    CASE c{ straightSpine(), { 0, 1, 2, 3 }, { 0, 1, 2, 3 } };

    std::vector<BUNDLE::PAD_END> starts, ends;
    padsFor( c.m_spine, c.m_start, c.m_target, starts, ends );

    BUNDLE::PARAMS uniformParams = params();
    uniformParams.m_uniformPitch = true;

    BUNDLE bundle( starts, ends, c.m_spine, params() );
    BUNDLE uniform( starts, ends, c.m_spine, uniformParams );

    checkBundle( bundle, starts, ends, params() );
    checkWidths( bundle );
    picture( bundle );

    BOOST_CHECK( bundle.Spreads().empty() );
    BOOST_CHECK_EQUAL( bundle.Pitch(), bundle.TightPitch() );
    BOOST_REQUIRE_EQUAL( bundle.Runs().size(), uniform.Runs().size() );

    for( size_t i = 0; i < bundle.Runs().size(); i++ )
    {
        const BUNDLE::RUN& a = bundle.Runs()[i];
        const BUNDLE::RUN& b = uniform.Runs()[i];
        BOOST_REQUIRE_EQUAL( a.m_pieces.size(), b.m_pieces.size() );

        for( size_t k = 0; k < a.m_pieces.size(); k++ )
            BOOST_CHECK( a.m_pieces[k].m_line.CPoints() == b.m_pieces[k].m_line.CPoints() );
    }
}


BOOST_AUTO_TEST_CASE( PitchSwapSpreadsAtTheWindow )
{
    // One swap: tight away from the window, a via's room at its vias
    CASE c{ straightSpine(), { 0, 1, 2, 3 }, { 0, 2, 1, 3 } };

    std::vector<BUNDLE::PAD_END> starts, ends;
    std::unique_ptr<BUNDLE>      bundle = buildCase( c, starts, ends );

    checkBundle( *bundle, starts, ends, params() );
    checkWidths( *bundle );
    picture( *bundle );

    BOOST_CHECK( !bundle->UniformPitch() );
    BOOST_REQUIRE_EQUAL( bundle->Spreads().size(), 1 );
    BOOST_REQUIRE_EQUAL( bundle->Windows().size(), 1 );

    // The spread covers the window and a via's reach past it, and closes on the straight
    const BUNDLE::SPREAD& z = bundle->Spreads().front();
    const BUNDLE::WINDOW& w = bundle->Windows().front();

    BOOST_CHECK_LE( z.m_s0, w.m_s0 );
    BOOST_CHECK_GE( z.m_s1, w.m_s1 );
    BOOST_CHECK_GT( z.m_in, 0.0 );
    BOOST_CHECK_LT( z.m_out, bundle->Length() );
    BOOST_CHECK_CLOSE_FRACTION( z.m_s0 - z.m_in, bundle->RampLength(), 1e-9 );

    // Both body ends at the track pitch: the fans meet tight lanes
    for( double s : { 0.0, bundle->Length() } )
        BOOST_CHECK_CLOSE_FRACTION( bundle->PitchAt( s ), bundle->TightPitch(), 1e-9 );
}


BOOST_AUTO_TEST_CASE( PitchFullReversal )
{
    CASE c{ straightSpine(), { 0, 1, 2, 3, 4, 5 }, { 5, 4, 3, 2, 1, 0 } };

    std::vector<BUNDLE::PAD_END> starts, ends;
    std::unique_ptr<BUNDLE>      bundle = buildCase( c, starts, ends );

    checkBundle( *bundle, starts, ends, params() );
    checkWidths( *bundle );
    picture( *bundle );

    BOOST_CHECK( !bundle->UniformPitch() );
    BOOST_CHECK_EQUAL( bundle->Windows().size(), 5 );
}


BOOST_AUTO_TEST_CASE( PitchUnderpassRows )
{
    // An F.Cu crossing and no stage: spread at the two rows, tight before, between when there
    // is room, and after
    CASE c{ straightSpine(), { 0, 1, 2, 3 }, { 0, 1, 2, 3 } };

    std::vector<BUNDLE::PAD_END> starts, ends;
    padsFor( c.m_spine, c.m_start, c.m_target, starts, ends );

    OBSTACLES obstacles;
    obstacles.m_tracks.push_back( across( 30, 5, 0.3, FRONT, 1.0 ) );

    BUNDLE bundle( starts, ends, c.m_spine, obstacles.Params() );

    checkBundle( bundle, starts, ends, params(), 2 * 4 );
    checkObstacles( bundle, obstacles );
    checkWidths( bundle );
    picture( bundle, &obstacles );

    BOOST_CHECK( !bundle.UniformPitch() );
    BOOST_REQUIRE_EQUAL( bundle.Underpasses().size(), 1 );
    BOOST_CHECK( !bundle.Spreads().empty() );
}


BOOST_AUTO_TEST_CASE( PitchDetourNextToWindow )
{
    // A swap, and a hole in the bundle's way just past where its stage goes: the bundle
    // detours round it at the track pitch, and the stage's spread keeps clear of it
    CASE c{ straightSpine(), { 0, 1, 2, 3 }, { 0, 2, 1, 3 } };

    std::vector<BUNDLE::PAD_END> starts, ends;
    padsFor( c.m_spine, c.m_start, c.m_target, starts, ends );

    BUNDLE plain( starts, ends, c.m_spine, params() );
    BOOST_REQUIRE_EQUAL( plain.Windows().size(), 1 );

    const double x = plain.Windows().front().m_s1 / 1e6 + 1.5;

    OBSTACLES obstacles;
    obstacles.m_holes.push_back( { VECTOR2I( mm( x ), mm( 0.3 ) ), mm( 1.2 ) } );

    BUNDLE bundle( starts, ends, c.m_spine, obstacles.Params() );
    reportDetours( bundle );

    checkBundle( bundle, starts, ends, params() );
    checkObstacles( bundle, obstacles );
    checkUserVertices( bundle, c.m_spine );
    checkWidths( bundle );
    picture( bundle, &obstacles );

    BOOST_CHECK( !bundle.UniformPitch() );
    BOOST_CHECK_EQUAL( bundle.BlockedBothCount(), 0 );
    BOOST_REQUIRE_EQUAL( bundle.Deflections().size(), 1 );
    BOOST_REQUIRE_EQUAL( bundle.Windows().size(), 1 );

    // Shifted for the tight bundle: no more than its half width, the hole's reach and a step
    const double half = ( bundle.TightWidth() - bundle.TightPitch() ) / 2.0;
    const double reach = half + mm( 0.6 ) + params().m_trackWidth / 2.0 + params().m_clearance;

    BOOST_CHECK_LE( std::abs( bundle.Deflections().front().m_shift ),
                    reach - mm( 0.3 ) + bundle.TightPitch() / 2.0 + 1.0 );

    BOOST_TEST_MESSAGE( "hole at x " << x << " mm; window " << bundle.Windows().front().m_s0 / 1e6
                        << " .. " << bundle.Windows().front().m_s1 / 1e6 << " mm" );
}


BOOST_AUTO_TEST_CASE( PitchRampKeepsSpacing )
{
    // Wide bundles spread and close over longer ramps; the spacing holds on the copper
    for( int lanes : { 2, 3, 8, 12 } )
    {
        BOOST_TEST_CONTEXT( lanes << " lanes" )
        {
            std::vector<int> start, target;

            for( int i = 0; i < lanes; i++ )
            {
                start.push_back( i );
                target.push_back( i );
            }

            std::swap( target[0], target[1] );

            CASE c{ { VECTOR2I( 0, 0 ), VECTOR2I( mm( 80 ), 0 ) }, start, target };

            std::vector<BUNDLE::PAD_END> starts, ends;
            std::unique_ptr<BUNDLE>      bundle = buildCase( c, starts, ends );

            checkBundle( *bundle, starts, ends, params() );
            checkWidths( *bundle );
            BOOST_CHECK( !bundle->UniformPitch() );
            BOOST_TEST_MESSAGE( lanes << " lanes: ramp " << bundle->RampLength() / 1e6 << " mm" );
        }
    }
}


BOOST_AUTO_TEST_CASE( PitchLaneGapAdjustable )
{
    // The lane gap is the user's: wider than the clearance, a wider bundle on plain stretches,
    // every check as strict; below the clearance, raised to it and said so
    CASE c{ straightSpine(), { 0, 1, 2, 3 }, { 0, 2, 1, 3 } };

    std::vector<BUNDLE::PAD_END> starts, ends;
    padsFor( c.m_spine, c.m_start, c.m_target, starts, ends );

    BUNDLE narrow( starts, ends, c.m_spine, params() );

    for( int gap : { mm( 0.3 ), mm( 0.5 ) } )
    {
        BOOST_TEST_CONTEXT( "gap " << gap )
        {
            BUNDLE::PARAMS p = params();
            p.m_laneGap = gap;

            BUNDLE wide( starts, ends, c.m_spine, p );

            checkBundle( wide, starts, ends, params() );
            checkWidths( wide, gap );

            BOOST_CHECK_EQUAL( wide.LaneGap(), gap );
            BOOST_CHECK( !wide.LaneGapRaised() );
            BOOST_CHECK_GT( copperWidthAt( wide, plainStretch( wide ) ),
                            copperWidthAt( narrow, plainStretch( narrow ) ) );
        }
    }

    // As wide as the vias need: no spread at all
    BUNDLE::PARAMS p = params();
    p.m_laneGap = p.m_viaDiameter;

    BUNDLE even( starts, ends, c.m_spine, p );

    checkBundle( even, starts, ends, params() );
    BOOST_CHECK_EQUAL( even.Pitch(), even.TightPitch() );
    BOOST_CHECK( even.Spreads().empty() );

    p.m_laneGap = mm( 0.1 );

    BUNDLE raised( starts, ends, c.m_spine, p );

    checkBundle( raised, starts, ends, params() );
    checkWidths( raised );
    BOOST_CHECK( raised.LaneGapRaised() );
    BOOST_CHECK_EQUAL( raised.LaneGap(), params().m_clearance );
    BOOST_CHECK_EQUAL( raised.TightPitch(), narrow.TightPitch() );
}


BOOST_AUTO_TEST_SUITE_END()



/**
 * Peel-offs, the builder: nets leaving the bundle along the way, each to its pad beside the
 * spine (BRAID_BUNDLE::PARAMS::m_peel).  Every case keeps every spacing check of checkBundle()
 * (the peels are fan pieces, so they are checked with the rest), and a bundle where every net
 * rides to the end is the bundle of before.
 */
BOOST_AUTO_TEST_SUITE( PnsBraidPeelBuilder )


namespace
{

/// params() with peel-offs on.
BUNDLE::PARAMS peelParams()
{
    BUNDLE::PARAMS p = params();
    p.m_peel.m_enabled = true;
    return p;
}


/**
 * Pads for a straight spine along x from 0 to aLength (mm), nets 0 .. aCount - 1 in start lane
 * order: start pads 3 mm before it, end pads 3 mm past it in the same order, but the nets in
 * aBeside, whose end pad is a part's pad at ( x, y ) mm instead (y < 0 is lane 0's side).
 */
void besidePads( int aCount, double aLength, const std::map<int, VECTOR2D>& aBeside,
                 std::vector<BUNDLE::PAD_END>& aStarts, std::vector<BUNDLE::PAD_END>& aEnds )
{
    std::vector<int> order;

    for( int i = 0; i < aCount; i++ )
        order.push_back( i );

    padsFor( { VECTOR2I( 0, 0 ), VECTOR2I( mm( aLength ), 0 ) }, order, order, aStarts, aEnds );

    for( BUNDLE::PAD_END& pad : aEnds )
    {
        auto it = aBeside.find( pad.m_net );

        if( it == aBeside.end() )
            continue;

        pad.m_pos = VECTOR2I( mm( it->second.x ), mm( it->second.y ) );
        pad.m_size = VECTOR2I( mm( 0.8 ), mm( 1.6 ) );
    }

    // The ends' pads that stay: a row at the end, the nets beside taken out of it
    std::vector<BUNDLE::PAD_END> atEnd;

    for( const BUNDLE::PAD_END& pad : aEnds )
    {
        if( !aBeside.count( pad.m_net ) )
            atEnd.push_back( pad );
    }

    for( size_t i = 0; i < atEnd.size(); i++ )
    {
        const double centre = ( atEnd.size() - 1 ) / 2.0;

        for( BUNDLE::PAD_END& pad : aEnds )
        {
            if( pad.m_net == atEnd[i].m_net )
                pad.m_pos = VECTOR2I( mm( aLength + 3 ), KiROUND( ( i - centre ) * mm( 1 ) ) );
        }
    }
}


std::vector<VECTOR2I> straight( double aLength )
{
    return { VECTOR2I( 0, 0 ), VECTOR2I( mm( aLength ), 0 ) };
}


const BUNDLE::EXIT* exitOf( const BUNDLE& aBundle, int aNet )
{
    return aBundle.ExitOf( aNet );
}

} // namespace


BOOST_AUTO_TEST_CASE( AllToEndIsToday )
{
    // Every case of before, built with peel-offs on: every net rides to the end, the same copper
    // and the same words, digest for digest
    std::vector<CASE> cases = {
        { straightSpine(), { 0, 1, 2, 3 }, { 0, 1, 2, 3 } },
        { straightSpine(), { 0, 1, 2, 3 }, { 0, 2, 1, 3 } },
        { straightSpine(), { 0, 1, 2, 3, 4, 5 }, { 5, 4, 3, 2, 1, 0 } },
        { straightSpine(), { 0, 1, 2, 3, 4 }, { 2, 0, 4, 1, 3 } },
        { { VECTOR2I( 0, 0 ), VECTOR2I( mm( 30 ), 0 ), VECTOR2I( mm( 30 ), mm( 30 ) ) },
          { 0, 1, 2, 3 }, { 3, 2, 1, 0 } },
        { { VECTOR2I( 0, 0 ), VECTOR2I( mm( 20 ), mm( 5 ) ), VECTOR2I( mm( 40 ), mm( -5 ) ),
            VECTOR2I( mm( 60 ), 0 ) },
          { 0, 1, 2, 3, 4 }, { 4, 0, 1, 2, 3 } } };

    OBSTACLES obstacles;
    obstacles.m_tracks.push_back( across( 30, 6, 0.3, FRONT ) );
    obstacles.m_holes.push_back( { VECTOR2I( mm( 45 ), mm( 0.4 ) ), mm( 1.0 ) } );

    for( size_t k = 0; k < cases.size(); k++ )
    {
        BOOST_TEST_CONTEXT( "case " << k )
        {
            std::vector<BUNDLE::PAD_END> starts, ends;
            padsFor( cases[k].m_spine, cases[k].m_start, cases[k].m_target, starts, ends );

            for( bool board : { false, true } )
            {
                BUNDLE::PARAMS off = board ? obstacles.Params() : params();
                BUNDLE::PARAMS on = off;
                on.m_peel.m_enabled = true;

                BUNDLE before( starts, ends, cases[k].m_spine, off );
                BUNDLE after( starts, ends, cases[k].m_spine, on );

                BOOST_CHECK( !after.PeelsOff() );
                BOOST_CHECK( after.Exits().empty() );
                BOOST_CHECK_EQUAL( BRAID_QA::DigestText( before ), BRAID_QA::DigestText( after ) );
            }
        }
    }
}


BOOST_AUTO_TEST_CASE( OneLeavesEarly )
{
    // Six nets along 60 mm; net 0, on lane 0's edge, has its pad 5 mm off that side at 20 mm
    std::vector<BUNDLE::PAD_END> starts, ends;
    besidePads( 6, 60, { { 0, VECTOR2D( 20, -5 ) } }, starts, ends );

    BUNDLE bundle( starts, ends, straight( 60 ), peelParams() );

    checkBundle( bundle, starts, ends, params() );
    picture( bundle );

    BOOST_REQUIRE( bundle.PeelsOff() );
    BOOST_REQUIRE_EQUAL( bundle.Exits().size(), 1 );

    const BUNDLE::EXIT& exit = bundle.Exits().front();

    BOOST_CHECK_EQUAL( exit.m_net, 0 );
    BOOST_CHECK( exit.m_side == PNS::BRAID_EXITS::SIDE::LEFT );
    BOOST_CHECK( exit.m_drawn );
    BOOST_CHECK( exit.m_how != BUNDLE::FAN_HOW::NONE );
    BOOST_CHECK( bundle.ExitProblems().empty() );
    BOOST_CHECK_EQUAL( bundle.ViaCount(), 0 );

    // Before its pad (it leaves a little before the spine passes nearest), on the spine
    const double padS = mm( 20 ) - bundle.TrimStart();

    BOOST_CHECK_LT( exit.m_s, padS );
    BOOST_CHECK_GT( exit.m_s, padS - mm( 5 ) );

    // The body narrows: past the exit the lanes left are the five of the far side, the far
    // edge where it was
    double lo0 = 0.0, hi0 = 0.0, lo1 = 0.0, hi1 = 0.0;

    bundle.LaneOffsets( exit.m_s - mm( 1 ), lo0, hi0 );
    bundle.LaneOffsets( exit.m_s + mm( 1 ), lo1, hi1 );

    BOOST_CHECK_CLOSE( hi0, hi1, 1e-6 );
    BOOST_CHECK_CLOSE( lo1 - lo0, bundle.TightPitch(), 1e-6 );

    // The net's body stops at its exit; its peel leaves the lane along it, no kink
    const BUNDLE::RUN* run = bundle.RunOf( 0 );
    BOOST_REQUIRE( run );
    BOOST_CHECK( run->m_bodyEnd == exit.m_lane );
    BOOST_CHECK_CLOSE( run->m_bodyEndS, exit.m_s, 1e-9 );
    BOOST_CHECK( run->m_endPad == ends[0].m_pos );

    const BUNDLE::PIECE& peel = run->m_pieces.back();

    BOOST_REQUIRE( peel.m_fan && peel.m_kind == BUNDLE::PIECE_KIND::TRACK );
    BOOST_REQUIRE_GE( peel.m_line.PointCount(), 2 );

    const VECTOR2D first = VECTOR2D( peel.m_line.CPoint( 1 ) - peel.m_line.CPoint( 0 ) );
    BOOST_CHECK_LT( std::abs( first.y ) / first.EuclideanNorm(), 0.02 );
    BOOST_CHECK_GT( first.x, 0.0 );
}


BOOST_AUTO_TEST_CASE( BothSidesOnePlace )
{
    // Net 0 (lane 0's edge) and net 5 (the far edge) both have their pads 5 mm off the spine at
    // 25 mm, either side: they leave at the same place, one each way
    std::vector<BUNDLE::PAD_END> starts, ends;
    besidePads( 6, 60, { { 0, VECTOR2D( 25, -5 ) }, { 5, VECTOR2D( 25, 5 ) } }, starts, ends );

    BUNDLE bundle( starts, ends, straight( 60 ), peelParams() );

    checkBundle( bundle, starts, ends, params() );
    picture( bundle );

    BOOST_REQUIRE_EQUAL( bundle.Exits().size(), 2 );

    const BUNDLE::EXIT* left = exitOf( bundle, 0 );
    const BUNDLE::EXIT* right = exitOf( bundle, 5 );

    BOOST_REQUIRE( left && right );
    BOOST_CHECK( left->m_side == PNS::BRAID_EXITS::SIDE::LEFT );
    BOOST_CHECK( right->m_side == PNS::BRAID_EXITS::SIDE::RIGHT );
    BOOST_CHECK_CLOSE( left->m_s, right->m_s, 1e-6 );
    BOOST_CHECK( left->m_how != BUNDLE::FAN_HOW::NONE && right->m_how != BUNDLE::FAN_HOW::NONE );
    BOOST_CHECK( bundle.ExitProblems().empty() );
    BOOST_CHECK( bundle.FanGaps().empty() );
}


BOOST_AUTO_TEST_CASE( SameSideInOrder )
{
    // Nets 0, 1, 2 to a row of pads 6 mm off lane 0's side, 2.54 mm apart: the outermost leaves
    // first to the first pad, each the next a peel length or more later, none crossing
    std::vector<BUNDLE::PAD_END> starts, ends;
    besidePads( 6, 60,
                { { 0, VECTOR2D( 25, -6 ) }, { 1, VECTOR2D( 27.54, -6 ) },
                  { 2, VECTOR2D( 30.08, -6 ) } },
                starts, ends );

    BUNDLE bundle( starts, ends, straight( 60 ), peelParams() );

    checkBundle( bundle, starts, ends, params() );
    picture( bundle );

    BOOST_REQUIRE_EQUAL( bundle.Exits().size(), 3 );

    for( int k = 0; k < 3; k++ )
    {
        BOOST_CHECK_EQUAL( bundle.Exits()[k].m_net, k );
        BOOST_CHECK_EQUAL( bundle.Exits()[k].m_rank, k );
        BOOST_CHECK( bundle.Exits()[k].m_how != BUNDLE::FAN_HOW::NONE );

        if( k > 0 )
        {
            BOOST_CHECK_GE( bundle.Exits()[k].m_s - bundle.Exits()[k - 1].m_s,
                            bundle.PeelLength() - 1e-6 );
        }
    }

    BOOST_CHECK( bundle.ExitProblems().empty() );
}


BOOST_AUTO_TEST_CASE( StageBeforeTheExit )
{
    // Net 2, in the middle of five, leaves lane 0's side first: it crosses nets 0 and 1 in a
    // stage that ends before it leaves
    std::vector<BUNDLE::PAD_END> starts, ends;
    besidePads( 5, 60, { { 2, VECTOR2D( 30, -6 ) } }, starts, ends );

    BUNDLE bundle( starts, ends, straight( 60 ), peelParams() );

    checkBundle( bundle, starts, ends, params() );
    picture( bundle );

    BOOST_REQUIRE_EQUAL( bundle.Exits().size(), 1 );
    BOOST_REQUIRE_EQUAL( bundle.Windows().size(), 1 );

    const BUNDLE::EXIT& exit = bundle.Exits().front();

    BOOST_CHECK_EQUAL( exit.m_net, 2 );
    BOOST_CHECK( exit.m_drawn );
    BOOST_CHECK( exit.m_how != BUNDLE::FAN_HOW::NONE );
    BOOST_CHECK_LT( bundle.Windows().front().m_s1, exit.m_s );
    BOOST_CHECK_GE( exit.m_s, bundle.Plan()->Need( 2 ) - 1e-6 );
    BOOST_CHECK( bundle.ExitProblems().empty() );

    // The stage is the plan's: net 2 now outermost on lane 0's side
    BOOST_CHECK_EQUAL( bundle.Plan()->TargetOrder().front(), 2 );
}


BOOST_AUTO_TEST_CASE( LateRetriedThenReported )
{
    // Net 2 leaves lane 0's side near the end of a short spine, after crossing nets 0 and 1;
    // the exits must stay well clear of the end, so its stage cannot end in time: the stages
    // are laid out again first fit, then it is reported late and inside, and left out at its
    // exit, its copper stopping in its lane
    // B.Cu copper under the bundle most of the way: no stage stands on it
    std::vector<BUNDLE::PAD_END> starts, ends;
    besidePads( 5, 30, { { 2, VECTOR2D( 28, -5 ) } }, starts, ends );

    OBSTACLES obstacles;
    obstacles.m_tracks.push_back( { SEG( VECTOR2I( mm( -1 ), 0 ), VECTOR2I( mm( 20 ), 0 ) ),
                                    mm( 3 ), BACK } );

    BUNDLE::PARAMS p = obstacles.Params();
    p.m_peel.m_enabled = true;
    p.m_peel.m_endRoom = mm( 6 );
    p.m_peel.m_endZone = mm( 1 );

    BUNDLE bundle( starts, ends, straight( 30 ), p );

    picture( bundle );

    BOOST_REQUIRE( bundle.PeelsOff() );
    BOOST_REQUIRE_EQUAL( bundle.Exits().size(), 1 );
    for( const BUNDLE::WINDOW& w : bundle.Windows() )
        BOOST_TEST_MESSAGE( "window " << w.m_s0 / 1e6 << " .. " << w.m_s1 / 1e6 );

    BOOST_TEST_MESSAGE( "length " << bundle.Length() / 1e6 << " exit at "
                        << bundle.Exits().front().m_s / 1e6 << " need "
                        << bundle.Plan()->Need( 2 ) / 1e6 );

    BOOST_CHECK( bundle.StagesRetried() );

    int late = 0;
    int inside = 0;

    for( const PNS::BRAID_EXITS::PROBLEM& problem : bundle.ExitProblems() )
    {
        late += problem.m_kind == PNS::BRAID_EXITS::PROBLEM_KIND::LATE;
        inside += problem.m_kind == PNS::BRAID_EXITS::PROBLEM_KIND::INSIDE;
    }

    BOOST_CHECK_EQUAL( late, 1 );
    BOOST_CHECK_EQUAL( inside, 1 );

    const BUNDLE::EXIT& exit = bundle.Exits().front();

    BOOST_CHECK( !exit.m_drawn );
    BOOST_CHECK( exit.m_how == BUNDLE::FAN_HOW::NONE );

    // Left out where it would leave: named, its copper ending in its lane there
    bool gap = false;

    for( const BUNDLE::FAN_GAP& g : bundle.FanGaps() )
        gap |= g.m_net == 2 && g.m_peel && g.m_lane == exit.m_lane;

    BOOST_CHECK( gap );

    const BUNDLE::RUN* run = bundle.RunOf( 2 );
    BOOST_REQUIRE( run );
    BOOST_CHECK( run->m_pieces.back().m_line.CLastPoint() == exit.m_lane );

    // Nothing through the other lanes: every check holds, its one dive via counted
    int vias = 0;

    for( const BUNDLE::RUN& r : bundle.Runs() )
    {
        for( const BUNDLE::PIECE& piece : r.m_pieces )
            vias += piece.m_kind == BUNDLE::PIECE_KIND::VIA;
    }

    checkBundle( bundle, starts, ends, params(), vias );
    checkObstacles( bundle, obstacles );
}


BOOST_AUTO_TEST_CASE( NudgedLaterAndSentToTheEnd )
{
    // The user's nudge moves an exit along; sent to the end, the net rides there and fans out
    std::vector<BUNDLE::PAD_END> starts, ends;
    besidePads( 4, 60, { { 0, VECTOR2D( 20, -5 ) } }, starts, ends );

    BUNDLE plain( starts, ends, straight( 60 ), peelParams() );
    BOOST_REQUIRE_EQUAL( plain.Exits().size(), 1 );

    BUNDLE::PARAMS p = peelParams();
    p.m_peel.m_nudges[0] = mm( 4 );

    BUNDLE nudged( starts, ends, straight( 60 ), p );

    checkBundle( nudged, starts, ends, params() );
    BOOST_REQUIRE_EQUAL( nudged.Exits().size(), 1 );
    BOOST_CHECK_CLOSE( nudged.Exits().front().m_s - plain.Exits().front().m_s, mm( 4 ), 1e-6 );

    p.m_peel.m_toEnd.insert( 0 );

    BUNDLE toEnd( starts, ends, straight( 60 ), p );

    BOOST_CHECK( toEnd.Exits().empty() );
    BOOST_CHECK( !toEnd.PeelsOff() );
}


BOOST_AUTO_TEST_CASE( NarrowerBodyIsProbedNarrower )
{
    // A short F.Cu track that only the lane of the net gone would touch: with peel-offs the
    // body passes it as it is (nothing blocked); probed at full width (fixed lanes) it is in
    // the way (an underpass)
    std::vector<BUNDLE::PAD_END> starts, ends;
    besidePads( 6, 60, { { 0, VECTOR2D( 15, -5 ) } }, starts, ends );

    OBSTACLES obstacles;

    // Lane 0 sits 2.5 pitches to its side of the spine: the track 0.35 mm further out
    const double pitch = ( params().m_trackWidth + params().m_clearance + 10 ) / 1e6;
    const double y = -2.5 * pitch - 0.35;

    obstacles.m_tracks.push_back( { SEG( VECTOR2I( mm( 40 ), mm( y ) ), VECTOR2I( mm( 42 ), mm( y ) ) ),
                                    mm( 0.2 ), FRONT } );

    BUNDLE::PARAMS p = obstacles.Params();
    p.m_peel.m_enabled = true;

    BUNDLE narrow( starts, ends, straight( 60 ), p );

    checkBundle( narrow, starts, ends, params() );
    checkObstacles( narrow, obstacles );
    picture( narrow, &obstacles );

    BOOST_REQUIRE_EQUAL( narrow.Exits().size(), 1 );
    BOOST_TEST_MESSAGE( "exit at " << narrow.Exits().front().m_s / 1e6 << " trim "
                        << narrow.TrimStart() / 1e6 );

    for( const BUNDLE::SPAN& span : narrow.Blocked( FRONT ) )
        BOOST_TEST_MESSAGE( "blocked " << span.m_s0 / 1e6 << " .. " << span.m_s1 / 1e6 );

    BOOST_CHECK( narrow.Deflections().empty() );
    BOOST_CHECK( narrow.Blocked( FRONT ).empty() );

    p.m_peel.m_narrowing = BUNDLE::PARAMS::PEEL_PARAMS::NARROWING::FIXED;

    BUNDLE fixed( starts, ends, straight( 60 ), p );

    checkBundle( fixed, starts, ends, params(), fixed.ViaCount() );
    BOOST_CHECK( !fixed.Underpasses().empty() );
    checkObstacles( fixed, obstacles );
    BOOST_CHECK( !fixed.Blocked( FRONT ).empty() );
}


BOOST_AUTO_TEST_SUITE_END()


/*
 * Getting into the pads (the trial on real boards): the via fan, escape vias into pad fields,
 * pad rows the end fan could not handle.  Synthetic pad fields, the pure builder.
 */
BOOST_AUTO_TEST_SUITE( PnsBraidPads )

namespace
{

using PnsBraidBundle::padRow;
using PnsBraidBundle::checkFans;
using PnsBraidBundle::ROW_CASE;
using STYLE = PNS::BRAID_FAN_PARAMS::STYLE;

/**
 * Other nets' pads around the bundle's: on their layers to tracks, to every via (a via spans
 * every layer), answered by plain distances as the placer's world would, the fans' probes
 * included; and checked by the same distances.
 */
struct FIELD
{
    std::vector<BUNDLE::PAD_END> m_pads;   ///< Net -1: other nets.
    BUNDLE::PARAMS               m_params = params();

    static bool On( const BUNDLE::PAD_END& aPad, int aLayer )
    {
        return ( aLayer == FRONT && aPad.m_onFront ) || ( aLayer == BACK && aPad.m_onBack )
               || ( aPad.m_ownLayer >= 0 && aLayer == aPad.m_ownLayer );
    }

    bool TrackBlocked( const SEG& aSeg, int aLayer ) const
    {
        for( const BUNDLE::PAD_END& pad : m_pads )
        {
            if( On( pad, aLayer )
                && PNS::BRAID_FAN::PadDistance( pad, aSeg )
                           < m_params.m_trackWidth / 2.0 + m_params.m_clearance )
            {
                return true;
            }
        }

        return false;
    }

    bool ViaBlocked( const VECTOR2I& aPos ) const
    {
        for( const BUNDLE::PAD_END& pad : m_pads )
        {
            if( PNS::BRAID_FAN::PadDistance( pad, SEG( aPos, aPos ) )
                < m_params.m_viaDiameter / 2.0 + m_params.m_clearance )
            {
                return true;
            }
        }

        return false;
    }

    BUNDLE::PARAMS Params() const
    {
        BUNDLE::PARAMS p = m_params;

        p.m_trackBlocked = [this]( const SEG& aSeg, int aLayer, int )
                           {
                               return TrackBlocked( aSeg, aLayer );
                           };
        p.m_viaBlocked = [this]( const VECTOR2I& aPos, int )
                         {
                             return ViaBlocked( aPos );
                         };
        p.m_fanTrackBlocked = p.m_trackBlocked;
        p.m_fanViaBlocked = p.m_viaBlocked;
        return p;
    }

    /// Pieces too near a pad of the field: none, or say which.
    int Violations( const BUNDLE& aBundle ) const
    {
        int count = 0;

        for( const BUNDLE::RUN& run : aBundle.Runs() )
        {
            for( const BUNDLE::PIECE& piece : run.m_pieces )
            {
                for( const BUNDLE::PAD_END& pad : m_pads )
                {
                    double d = 0.0;
                    double need = 0.0;

                    if( piece.m_kind == BUNDLE::PIECE_KIND::VIA )
                    {
                        d = PNS::BRAID_FAN::PadDistance( pad, SEG( piece.m_pos, piece.m_pos ) );
                        need = m_params.m_viaDiameter / 2.0 + m_params.m_clearance;
                    }
                    else if( On( pad, piece.m_layer ) )
                    {
                        d = std::numeric_limits<double>::max();

                        for( int k = 0; k < piece.m_line.SegmentCount(); k++ )
                            d = std::min( d, PNS::BRAID_FAN::PadDistance( pad,
                                                                          piece.m_line.CSegment( k ) ) );

                        need = m_params.m_trackWidth / 2.0 + m_params.m_clearance;
                    }
                    else
                    {
                        continue;
                    }

                    if( d < need - 1.0 && count++ < 5 )
                    {
                        BOOST_ERROR( "net " << run.m_net << " "
                                     << ( piece.m_kind == BUNDLE::PIECE_KIND::VIA ? "via" : "track" )
                                     << " is " << d << " from the field pad at " << pad.m_pos
                                     << ", need " << need );
                    }
                }
            }
        }

        return count;
    }
};


/// The picture, every pad drawn (the bundle's green, the field's grey), tracks on the pads'
/// own layer orange.
void padsPicture( const BUNDLE& aBundle, const BUNDLE::PARAMS& aParams,
                  const std::vector<BUNDLE::PAD_END>& aStarts,
                  const std::vector<BUNDLE::PAD_END>& aEnds, const FIELD* aField,
                  const std::string& aSuffix = "", const std::string& aCaption = "" )
{
    if( !BRAID_QA::SVG::Enabled() )
        return;

    BRAID_QA::SVG svg( "PnsBraidPads_"
                       + boost::unit_test::framework::current_test_case().p_name.get() + aSuffix );

    auto drawPad =
            [&]( const BUNDLE::PAD_END& aPad, const std::string& aColor )
            {
                if( aPad.m_round )
                {
                    svg.Circle( aPad.m_pos, aPad.m_size.x, aColor, 0.7 );
                    return;
                }

                const VECTOR2D u( std::cos( aPad.m_orient ), std::sin( aPad.m_orient ) );
                const VECTOR2D v( -u.y, u.x );
                const VECTOR2D c( aPad.m_pos );
                const double   hx = aPad.m_size.x / 2.0;
                const double   hy = aPad.m_size.y / 2.0;
                SHAPE_LINE_CHAIN outline;

                for( const VECTOR2D& q : { c + u * hx + v * hy, c - u * hx + v * hy,
                                           c - u * hx - v * hy, c + u * hx - v * hy } )
                {
                    outline.Append( VECTOR2I( KiROUND( q.x ), KiROUND( q.y ) ) );
                }

                outline.SetClosed( true );
                svg.Polygon( outline, aColor, 0.7 );
            };

    if( aField )
    {
        for( const BUNDLE::PAD_END& pad : aField->m_pads )
            drawPad( pad, BRAID_QA::OBSTACLE_FRONT );
    }

    for( const std::vector<BUNDLE::PAD_END>* list : { &aStarts, &aEnds } )
    {
        for( const BUNDLE::PAD_END& pad : *list )
            drawPad( pad, BRAID_QA::PAD_COLOR );
    }

    BRAID_QA::DrawBundle( svg, aBundle, FRONT, BACK, aParams.m_trackWidth, aParams.m_viaDiameter,
                          aParams.m_viaDrill, mm( 0.3 ) );

    for( const BUNDLE::RUN& run : aBundle.Runs() )
    {
        for( const BUNDLE::PIECE& piece : run.m_pieces )
        {
            if( piece.m_kind == BUNDLE::PIECE_KIND::TRACK && piece.m_layer != FRONT
                && piece.m_layer != BACK )
            {
                svg.Chain( piece.m_line, aParams.m_trackWidth, "#ff7f0e", 0.9 );
            }
        }
    }

    // Again on top: the vias of the fans over the tracks into their pads
    for( const BUNDLE::RUN& run : aBundle.Runs() )
    {
        for( const BUNDLE::PIECE& piece : run.m_pieces )
        {
            if( piece.m_kind == BUNDLE::PIECE_KIND::VIA )
                svg.Via( piece.m_pos, aParams.m_viaDiameter, aParams.m_viaDrill );
        }
    }

    if( !aCaption.empty() )
        svg.Caption( aCaption );

    svg.Caption( "front red, back blue, the pads' own layer orange; bundle pads green, other "
                 "pads grey; vias gold" );
    BOOST_CHECK( svg.Write() );
}


/// The fan vias at the end (after the body's last piece), in run order.
std::vector<VECTOR2I> endFanVias( const BUNDLE& aBundle )
{
    std::vector<VECTOR2I> out;

    for( const BUNDLE::RUN& run : aBundle.Runs() )
    {
        for( auto it = run.m_pieces.rbegin(); it != run.m_pieces.rend() && it->m_fan; ++it )
        {
            if( it->m_kind == BUNDLE::PIECE_KIND::VIA )
                out.push_back( it->m_pos );
        }
    }

    return out;
}


/// The via fan, its escape spots and the in-pad via off: the fans as they were before them.
BUNDLE::PARAMS before( BUNDLE::PARAMS aParams )
{
    aParams.m_fan.m_viaFan = false;
    aParams.m_fan.m_escapeSpots = 0;
    return aParams;
}


/// Start pads for aNets, a 2.54 mm column 3 mm before a straight 60 mm spine's start.
std::vector<BUNDLE::PAD_END> startColumn( const std::vector<int>& aNets, double aPitch = 1.0 )
{
    const double half = ( aNets.size() - 1 ) / 2.0 * aPitch;
    return padRow( VECTOR2D( -3, -half ), VECTOR2D( 0, 1 ), aPitch, aNets, VECTOR2D( 1.2, 0.6 ) );
}

} // namespace


/**
 * (Trial 12) Ten pads on the back layer only, 0.5 mm apart: closer than a via pitch, so one via
 * each along its pad's way out (one diagonal row, before) leaves about half of them out.  The
 * via fan staggers them: two rows (a zig-zag), each via under its pad's column as near as the
 * spacing allows, every track straight between the vias it passes.  Every net reaches its pad;
 * the strict checks hold, and the board's hole to hole gap (larger here than the copper's) too.
 */
BOOST_AUTO_TEST_CASE( ViaFanStaggersDensePads )
{
    const std::vector<int> nets = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 9 };
    const double           pitch = 0.5;
    const double           half = ( nets.size() - 1 ) / 2.0 * pitch;

    std::vector<BUNDLE::PAD_END> starts = startColumn( nets );
    std::vector<BUNDLE::PAD_END> ends = padRow( VECTOR2D( 66, -half ), VECTOR2D( 0, 1 ), pitch,
                                                nets, VECTOR2D( 1.2, 0.3 ), 0.0, false, false,
                                                true );

    // Walls either side of the way in (other copper, as a connector's shell): one row of vias
    // a via pitch apart would be wider than the room between them
    FIELD field;
    field.m_params.m_holeClearance = mm( 0.6 );   // 0.9 mm between holes: more than the vias' 0.8

    for( double y : { -3.8, 3.8 } )
    {
        BUNDLE::PAD_END wall;
        wall.m_pos = VECTOR2I( mm( 63.5 ), mm( y ) );
        wall.m_size = VECTOR2I( mm( 4.0 ), mm( 1.0 ) );
        wall.m_net = -1;
        wall.m_onBack = true;
        field.m_pads.push_back( wall );
    }

    const BUNDLE::PARAMS p = field.Params();

    BUNDLE old( starts, ends, straightSpine(), before( p ) );
    BUNDLE bundle( starts, ends, straightSpine(), p );

    BOOST_TEST_MESSAGE( "before: " << old.FanGaps().size() << " left out; now "
                        << bundle.FanGaps().size() << ", via fan in " << bundle.ViaFanRows()
                        << " rows" );

    BOOST_CHECK_GT( old.FanGaps().size(), 0 );
    checkBundle( bundle, starts, ends, p, bundle.ViaCount() );
    checkFans( bundle, 0, STYLE::CURVED );
    BOOST_CHECK_EQUAL( field.Violations( bundle ), 0 );
    BOOST_CHECK_GE( bundle.ViaFanRows(), 2 );

    // Staggered: the vias stand at more than one depth, each a via pitch from the others
    const std::vector<VECTOR2I> vias = endFanVias( bundle );
    std::set<int>               depths;

    BOOST_CHECK_EQUAL( vias.size(), nets.size() );

    for( const VECTOR2I& v : vias )
    {
        depths.insert( KiROUND( v.x / 1e4 ) );
        BOOST_CHECK_GT( v.x, mm( 60 ) );
        BOOST_CHECK_LT( v.x, mm( 66 ) );
    }

    BOOST_CHECK_GE( depths.size(), 2 );

    // Built twice, the same
    BUNDLE again( starts, ends, straightSpine(), p );
    BOOST_CHECK_EQUAL( BRAID_QA::Digest( again ), BRAID_QA::Digest( bundle ) );

    padsPicture( old, p, starts, ends, &field, "_before" );
    padsPicture( bundle, p, starts, ends, &field, "", "the via fan: two staggered rows" );
}


/**
 * (Trial 8) An LGA field on a layer the bundle does not run on (as an LGA on F.Cu under a bundle
 * on inner layers): 5 x 5 round pads 1 mm apart, six of them the bundle's, three on the field's
 * edge and three deep inside.  Each is reached by a via beside it, between its neighbours (the
 * dog-bone), and a short track on its own layer; no via in a pad.  Before, a pad on neither
 * layer could not be reached at all; with vias only along the pads' ways out the inner ones are
 * left out.
 */
BOOST_AUTO_TEST_CASE( ViaFanLgaEscape )
{
    const int OWN = 2;

    BUNDLE::PARAMS p = params();
    p.m_trackWidth = mm( 0.15 );
    p.m_clearance = mm( 0.15 );
    p.m_viaDiameter = mm( 0.45 );
    p.m_viaDrill = mm( 0.2 );

    FIELD field;
    field.m_params = p;

    // The field's rows across the spine (y), its columns along it (x from 64 mm)
    std::map<std::pair<int, int>, int> ours = { { { 0, 0 }, 0 }, { { 0, 2 }, 1 }, { { 0, 4 }, 2 },
                                                { { 1, 1 }, 3 }, { { 2, 2 }, 4 }, { { 1, 3 }, 5 } };
    std::vector<BUNDLE::PAD_END> ends;

    for( int col = 0; col < 5; col++ )
    {
        for( int row = 0; row < 5; row++ )
        {
            BUNDLE::PAD_END pad;
            pad.m_pos = VECTOR2I( mm( 64 + col ), mm( row - 2.0 ) );
            pad.m_size = VECTOR2I( mm( 0.5 ), mm( 0.5 ) );
            pad.m_round = true;
            pad.m_onFront = false;
            pad.m_onBack = false;
            pad.m_ownLayer = OWN;

            auto it = ours.find( { col, row } );
            pad.m_net = it != ours.end() ? it->second : -1;

            ( it != ours.end() ? ends : field.m_pads ).push_back( pad );
        }
    }

    // In the order across the spine their lanes come in
    std::sort( ends.begin(), ends.end(),
               []( const BUNDLE::PAD_END& aA, const BUNDLE::PAD_END& aB )
               {
                   return aA.m_pos.y < aB.m_pos.y;
               } );

    std::vector<int> order;

    for( const BUNDLE::PAD_END& pad : ends )
        order.push_back( pad.m_net );

    std::vector<BUNDLE::PAD_END> starts = startColumn( order );

    const BUNDLE::PARAMS withField = field.Params();
    BUNDLE               old( starts, ends, straightSpine(), before( withField ) );
    BUNDLE               bundle( starts, ends, straightSpine(), withField );

    BOOST_TEST_MESSAGE( "before: " << old.FanGaps().size() << " left out; now "
                        << bundle.FanGaps().size() );

    BOOST_CHECK_GT( old.FanGaps().size(), 0 );
    checkBundle( bundle, starts, ends, p, bundle.ViaCount() );
    BOOST_CHECK_EQUAL( bundle.FanGaps().size(), 0 );
    BOOST_CHECK_EQUAL( field.Violations( bundle ), 0 );

    // Every end: a via beside its pad (within a pitch), not in it, and a track on the pad's
    // own layer into it
    for( const BUNDLE::RUN& run : bundle.Runs() )
    {
        BOOST_TEST_CONTEXT( "net " << run.m_net )
        {
            BOOST_REQUIRE( run.m_endFan != BUNDLE::FAN_HOW::NONE );
            BOOST_REQUIRE_GE( run.m_pieces.size(), 3 );

            const BUNDLE::PIECE& in = run.m_pieces.back();
            const BUNDLE::PIECE& via = run.m_pieces[run.m_pieces.size() - 2];

            BOOST_CHECK_EQUAL( in.m_layer, OWN );
            BOOST_REQUIRE( via.m_kind == BUNDLE::PIECE_KIND::VIA );
            BOOST_CHECK_LT( ( via.m_pos - run.m_endPad ).EuclideanNorm(), mm( 1.0 ) );
            BOOST_CHECK_GE( ( via.m_pos - run.m_endPad ).EuclideanNorm(),
                            mm( 0.25 ) + p.m_viaDiameter / 2 );
        }
    }

    padsPicture( bundle, p, starts, ends, &field, "", "an LGA field: a via beside each pad" );
}


/**
 * (Trial 8) The far row of a two-row SMD header, its near row's pads too wide for a track
 * between them: the far row cannot be reached on the front layer.  Each far net dives out of
 * its lane, runs on the back layer and comes up by a via beside its pad, behind or beside it
 * where its own row leaves room (before: only toward the body, between the rows, where there is
 * none, and the whole far row was left out).  What is left: the far row's dive vias, out of
 * lanes a track pitch apart, crowd the near row's tracks at the body's end; the plan would have
 * to bring the far row on the back layer to the end (no dive there), which it does not yet.
 */
BOOST_AUTO_TEST_CASE( ViaFanTwoRowHeader )
{
    const double pitch = 1.27;
    const double half = 4 / 2.0 * pitch;

    std::vector<BUNDLE::PAD_END> nearRow = padRow( VECTOR2D( 65, -half ), VECTOR2D( 0, 1 ), pitch,
                                                   { 0, 2, 4, 6, 8 }, VECTOR2D( 1.4, 0.95 ) );
    std::vector<BUNDLE::PAD_END> farRow = padRow( VECTOR2D( 67.2, -half + pitch / 2 ),
                                                  VECTOR2D( 0, 1 ), pitch, { 1, 3, 5, 7, 9 },
                                                  VECTOR2D( 1.4, 0.95 ) );
    std::vector<BUNDLE::PAD_END> ends = nearRow;

    ends.insert( ends.end(), farRow.begin(), farRow.end() );

    std::sort( ends.begin(), ends.end(),
               []( const BUNDLE::PAD_END& aA, const BUNDLE::PAD_END& aB )
               {
                   return aA.m_pos.y < aB.m_pos.y;
               } );

    std::vector<int> order;

    for( const BUNDLE::PAD_END& pad : ends )
        order.push_back( pad.m_net );

    std::vector<BUNDLE::PAD_END> starts = startColumn( order );
    const BUNDLE::PARAMS         p = params();

    BUNDLE old( starts, ends, straightSpine(), before( p ) );
    BUNDLE bundle( starts, ends, straightSpine(), p );

    BOOST_TEST_MESSAGE( "before: " << old.FanGaps().size() << " left out; now "
                        << bundle.FanGaps().size() );

    checkBundle( bundle, starts, ends, p, bundle.ViaCount() );
    BOOST_CHECK_LT( bundle.FanGaps().size(), old.FanGaps().size() );

    // Every far pad reached, by a via beside it
    for( const BUNDLE::PAD_END& pad : farRow )
    {
        const BUNDLE::RUN* run = bundle.RunOf( pad.m_net );
        BOOST_REQUIRE( run );
        BOOST_CHECK_MESSAGE( run->m_endFan == BUNDLE::FAN_HOW::HOP,
                             "far net " << pad.m_net << " not reached" );
    }

    padsPicture( old, p, starts, ends, nullptr, "_before" );
    padsPicture( bundle, p, starts, ends, nullptr, "", "a two-row header: the far row by vias" );
}


/**
 * (Trial 8) A QFP row behind a row of decoupling capacitors (other nets' pads on the front
 * layer, close in front of it): no track passes between the capacitors to the pads.  Each net
 * escapes by a via beside its pad, between the row and the capacitors, reached on the back
 * layer.
 */
BOOST_AUTO_TEST_CASE( ViaFanQfpBehindCapacitors )
{
    const double pitch = 0.65;
    const double half = 5 / 2.0 * pitch;

    std::vector<BUNDLE::PAD_END> ends = padRow( VECTOR2D( 68.5, -half ), VECTOR2D( 0, 1 ), pitch,
                                                { 0, 1, 2, 3, 4, 5 }, VECTOR2D( 1.5, 0.35 ) );
    std::vector<BUNDLE::PAD_END> starts = startColumn( { 0, 1, 2, 3, 4, 5 } );

    FIELD field;

    // 0603 capacitors two by two across the way in, 2.2 mm from the row's face: a wall
    for( int k = 0; k < 6; k++ )
    {
        for( double x : { 63.9, 65.1 } )
        {
            BUNDLE::PAD_END cap;
            cap.m_pos = VECTOR2I( mm( x ), mm( -2.5 + k * 1.0 ) );
            cap.m_size = VECTOR2I( mm( 0.9 ), mm( 0.95 ) );
            cap.m_net = -1;
            field.m_pads.push_back( cap );
        }
    }

    const BUNDLE::PARAMS p = field.Params();

    BUNDLE old( starts, ends, straightSpine(), before( p ) );
    BUNDLE bundle( starts, ends, straightSpine(), p );

    BOOST_TEST_MESSAGE( "before: " << old.FanGaps().size() << " left out; now "
                        << bundle.FanGaps().size() );

    checkBundle( bundle, starts, ends, params(), bundle.ViaCount() );
    BOOST_CHECK_EQUAL( field.Violations( bundle ), 0 );
    BOOST_CHECK_LT( bundle.FanGaps().size(), old.FanGaps().size() );

    padsPicture( old, params(), starts, ends, &field, "_before" );
    padsPicture( bundle, params(), starts, ends, &field, "", "a QFP row behind capacitors" );
}


/**
 * (Trial 11) Three differential pairs, (0,1) (2,3) (4,5), the first two swapping places: the
 * pair that crosses dives as one, its nets side by side through the stage.  At the end net 4's
 * pad is on the back layer only, its partner's on both: net 4 hops through the back layer, and
 * so does net 5, the pair never split by a hop (before: net 5 went straight on, the pair on two
 * layers at its pads).
 */
BOOST_AUTO_TEST_CASE( PairsDiveAndHopTogether )
{
    ROW_CASE c( { 0, 1, 2, 3, 4, 5 }, { 2, 3, 0, 1, 4, 5 } );

    for( BUNDLE::PAD_END& pad : c.m_ends )
    {
        if( pad.m_net == 4 )
        {
            pad.m_onFront = false;
            pad.m_onBack = true;
        }
        else if( pad.m_net == 5 )
        {
            pad.m_onBack = true;
        }
    }

    BUNDLE::PARAMS p = params();

    BUNDLE apart( c.m_starts, c.m_ends, c.m_spine, p );

    p.m_pairs = { { 0, 1 }, { 2, 3 }, { 4, 5 } };

    BUNDLE bundle( c.m_starts, c.m_ends, c.m_spine, p );

    checkBundle( bundle, c.m_starts, c.m_ends, params(), bundle.ViaCount() );
    BOOST_CHECK_EQUAL( bundle.FanGaps().size(), 0 );
    BOOST_CHECK_EQUAL( bundle.Plan()->PairsKept().size(), 3 );

    // Each pair dives together
    for( const auto& [pn, nn] : p.m_pairs )
        BOOST_CHECK_EQUAL( bundle.Plan()->Dives( pn ), bundle.Plan()->Dives( nn ) );

    BOOST_CHECK( bundle.Plan()->Dives( 0 ) || bundle.Plan()->Dives( 2 ) );

    // Both of the last pair through the back layer at the end; before, only net 4
    BOOST_CHECK( apart.RunOf( 4 )->m_endFan == BUNDLE::FAN_HOW::HOP );
    BOOST_CHECK( apart.RunOf( 5 )->m_endFan != BUNDLE::FAN_HOW::HOP );
    BOOST_CHECK( bundle.RunOf( 4 )->m_endFan == BUNDLE::FAN_HOW::HOP );
    BOOST_CHECK( bundle.RunOf( 5 )->m_endFan == BUNDLE::FAN_HOW::HOP );

    BUNDLE again( c.m_starts, c.m_ends, c.m_spine, p );
    BOOST_CHECK_EQUAL( BRAID_QA::Digest( again ), BRAID_QA::Digest( bundle ) );

    padsPicture( bundle, params(), c.m_starts, c.m_ends, nullptr, "",
                 "pairs (0,1) (2,3) (4,5): the crossing pair dives together; 4 and 5 hop together" );
}


/**
 * (Trial 2, finding 5) A pair never ends half connected: net 4's end pad is on neither layer (no
 * fan reaches it), its partner's is reachable.  Apart, net 5 connects alone; as a pair, net 5 is
 * left out with it at the end, both left out together.
 */
BOOST_AUTO_TEST_CASE( PairsLeftOutTogether )
{
    ROW_CASE c( { 0, 1, 2, 3, 4, 5 }, { 0, 1, 2, 3, 4, 5 } );

    for( BUNDLE::PAD_END& pad : c.m_ends )
    {
        if( pad.m_net == 4 )
        {
            pad.m_onFront = false;
            pad.m_onBack = false;
        }
    }

    BUNDLE::PARAMS p = params();

    BUNDLE apart( c.m_starts, c.m_ends, c.m_spine, p );

    p.m_pairs = { { 0, 1 }, { 2, 3 }, { 4, 5 } };

    BUNDLE bundle( c.m_starts, c.m_ends, c.m_spine, p );

    BOOST_CHECK( apart.RunOf( 4 )->m_endFan == BUNDLE::FAN_HOW::NONE );
    BOOST_CHECK( apart.RunOf( 5 )->m_endFan != BUNDLE::FAN_HOW::NONE );
    BOOST_CHECK( bundle.RunOf( 4 )->m_endFan == BUNDLE::FAN_HOW::NONE );
    BOOST_CHECK( bundle.RunOf( 5 )->m_endFan == BUNDLE::FAN_HOW::NONE );

    // The other pairs as they were
    for( int net = 0; net < 4; net++ )
        BOOST_CHECK( bundle.RunOf( net )->m_endFan != BUNDLE::FAN_HOW::NONE );
}


/**
 * (Trial 10a) Two rows of pads facing each other 9 mm apart, in the same order (ISA fingers to a
 * 74LS245): a body there has no room for its fans, and before most nets were left out.  No body:
 * each net one curve from pad to pad, the curves nested, every net connected, nothing closer
 * than the spacing.
 */
BOOST_AUTO_TEST_CASE( FacingRowsPadToPad )
{
    const std::vector<int> nets = { 0, 1, 2, 3, 4, 5, 6, 7 };

    // Fingers 2.54 mm apart on the left, the part's row 2.54 mm apart, shifted, on the right
    std::vector<BUNDLE::PAD_END> starts = padRow( VECTOR2D( 0, -8.89 ), VECTOR2D( 0, 1 ), 2.54,
                                                  nets, VECTOR2D( 2.0, 1.2 ) );
    std::vector<BUNDLE::PAD_END> ends = padRow( VECTOR2D( 9, -6.35 ), VECTOR2D( 0, 1 ), 2.54,
                                                nets, VECTOR2D( 2.0, 1.2 ) );
    const std::vector<VECTOR2I>  spine = { VECTOR2I( mm( 3 ), mm( 0 ) ), VECTOR2I( mm( 6 ), mm( 0 ) ) };

    BUNDLE::PARAMS p = params();

    p.m_fan.m_facingRows = false;
    BUNDLE old( starts, ends, spine, p );

    p.m_fan.m_facingRows = true;
    BUNDLE bundle( starts, ends, spine, p );

    int connectedBefore = 0;

    for( const BUNDLE::RUN& run : old.Runs() )
        connectedBefore += run.m_startFan != BUNDLE::FAN_HOW::NONE && run.m_endFan != BUNDLE::FAN_HOW::NONE;

    BOOST_TEST_MESSAGE( "before: " << connectedBefore << " of 8 connected" );

    BOOST_CHECK_LT( connectedBefore, 8 );
    BOOST_REQUIRE( bundle.Direct() );
    BOOST_CHECK_EQUAL( bundle.FanGaps().size(), 0 );
    BOOST_CHECK_EQUAL( bundle.ViaCount(), 0 );
    checkBundle( bundle, starts, ends, p, 0 );

    BUNDLE again( starts, ends, spine, p );
    BOOST_CHECK_EQUAL( BRAID_QA::Digest( again ), BRAID_QA::Digest( bundle ) );

    padsPicture( old, p, starts, ends, nullptr, "_before" );
    padsPicture( bundle, p, starts, ends, nullptr, "", "facing rows: no body, nested curves" );

    // The same onto a DIP's round through-hole pads (their way in straight toward the fingers)
    for( BUNDLE::PAD_END& pad : ends )
    {
        pad.m_size = VECTOR2I( mm( 1.6 ), mm( 1.6 ) );
        pad.m_round = true;
        pad.m_onBack = true;
    }

    BUNDLE round( starts, ends, spine, p );

    BOOST_CHECK( round.Direct() );
    BOOST_CHECK_EQUAL( round.FanGaps().size(), 0 );
    checkBundle( round, starts, ends, p, 0 );
    padsPicture( round, p, starts, ends, nullptr, "_round", "facing rows onto round pads" );
}


/**
 * (Trial 10b) A pad row parallel to the route (a DIP row the bundle runs along, interf_u): six
 * pads beside the spine's last 13 mm, to one side.  Before, those within the end's reach rode to
 * the end and its fan, which could not turn back along the row; now the row is recognised and
 * every net drops off by the side, one by one, as peel-offs.
 */
BOOST_AUTO_TEST_CASE( ParallelRowPeelsOff )
{
    // The first to leave (net 0) rides on the row's side of the bundle
    const std::vector<int>       nets = { 0, 1, 2, 3, 4, 5 };
    std::vector<BUNDLE::PAD_END> starts = startColumn( { 5, 4, 3, 2, 1, 0 } );
    std::vector<BUNDLE::PAD_END> ends = padRow( VECTOR2D( 27.3, 4.0 ), VECTOR2D( 1, 0 ), 2.54, nets,
                                                VECTOR2D( 0.6, 1.6 ) );
    const std::vector<VECTOR2I>  spine = { VECTOR2I( 0, 0 ), VECTOR2I( mm( 40 ), 0 ) };

    BUNDLE::PARAMS p = params();
    p.m_peel.m_enabled = true;
    p.m_peel.m_rowAlongside = false;

    BUNDLE old( starts, ends, spine, p );

    p.m_peel.m_rowAlongside = true;

    BUNDLE bundle( starts, ends, spine, p );

    auto sideExits =
            []( const BUNDLE& aBundle )
            {
                int count = 0;

                for( const BUNDLE::EXIT& e : aBundle.Exits() )
                    count += e.m_side != PNS::BRAID_EXITS::SIDE::END;

                return count;
            };

    BOOST_TEST_MESSAGE( "before: " << sideExits( old ) << " side exits, " << old.FanGaps().size()
                        << " left out; now " << sideExits( bundle ) << ", "
                        << bundle.FanGaps().size() );

    BOOST_CHECK_LT( sideExits( old ), (int) nets.size() );
    BOOST_CHECK_EQUAL( sideExits( bundle ), (int) nets.size() );
    BOOST_CHECK_LE( bundle.FanGaps().size(), old.FanGaps().size() );
    checkBundle( bundle, starts, ends, params(), bundle.ViaCount() );

    padsPicture( old, params(), starts, ends, nullptr, "_before" );
    padsPicture( bundle, params(), starts, ends, nullptr, "", "a pad row alongside: peel-offs" );
}


/**
 * (Trial 9) One layer change of the whole bundle along its run (the CM5's MIPI pairs do so mid
 * way): six nets onto pads on the back layer only, with a stage on the way.  Without a change
 * each net reaches its pad by a via near it.  With a change at 35 mm every net vias to the back
 * layer there, its lanes spread for the row, the stage before it, and the end fans run on the
 * back layer to the pads with no via: as many vias, the row in one place along the run.
 */
BOOST_AUTO_TEST_CASE( LayerChangeAlongTheRun )
{
    ROW_CASE c( { 0, 1, 2, 3, 4, 5 }, { 1, 0, 2, 3, 4, 5 } );

    for( BUNDLE::PAD_END& pad : c.m_ends )
    {
        pad.m_onFront = false;
        pad.m_onBack = true;
    }

    BUNDLE::PARAMS p = params();
    BUNDLE         before( c.m_starts, c.m_ends, c.m_spine, p );

    p.m_layerChange = mm( 35 );

    BUNDLE bundle( c.m_starts, c.m_ends, c.m_spine, p );

    BOOST_REQUIRE( bundle.LayerChange() );
    BOOST_CHECK_CLOSE( *bundle.LayerChange(), mm( 35 ), 1.0 );
    checkBundle( bundle, c.m_starts, c.m_ends, params(), bundle.ViaCount() );
    BOOST_CHECK_EQUAL( bundle.FanGaps().size(), 0 );
    BOOST_CHECK( bundle.Fits() );
    BOOST_CHECK_EQUAL( bundle.FanHops(), 0 );

    // Each net: down at the change, on the back layer to its pad; the stage's vias before it
    for( const BUNDLE::RUN& run : bundle.Runs() )
    {
        BOOST_TEST_CONTEXT( "net " << run.m_net )
        {
            BOOST_CHECK( run.m_bodyEndsDown );
            BOOST_CHECK_EQUAL( run.m_pieces.back().m_layer, BACK );
            BOOST_REQUIRE( !run.m_backSpans.empty() );
            BOOST_CHECK_LE( run.m_backSpans.back().m_s0, *bundle.LayerChange() + 1.0 );
        }
    }

    for( const BUNDLE::WINDOW& w : bundle.Windows() )
        BOOST_CHECK_LT( w.m_s1, *bundle.LayerChange() );

    BOOST_TEST_MESSAGE( "vias: " << before.ViaCount() << " without the change ("
                        << before.FanHops() << " hops at the pads), " << bundle.ViaCount()
                        << " with it" );
    BOOST_CHECK_LE( bundle.ViaCount(), before.ViaCount() );

    BUNDLE again( c.m_starts, c.m_ends, c.m_spine, p );
    BOOST_CHECK_EQUAL( BRAID_QA::Digest( again ), BRAID_QA::Digest( bundle ) );

    padsPicture( before, params(), c.m_starts, c.m_ends, nullptr, "_before" );
    padsPicture( bundle, params(), c.m_starts, c.m_ends, nullptr, "",
                 "the whole bundle changes to the back layer at 35 mm" );
}


BOOST_AUTO_TEST_SUITE_END()
