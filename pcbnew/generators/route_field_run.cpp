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

#include "route_field_run.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <set>

#include <base_units.h>
#include <board.h>
#include <board_commit.h>
#include <board_connected_item.h>
#include <board_design_settings.h>
#include <drc/drc_engine.h>
#include <drc/drc_item.h>
#include <footprint.h>
#include <math/util.h>
#include <pad.h>
#include <zone.h>
#include <zone_filler.h>

#include <generators/pcb_route_field.h>
#include <router/field_def.h>
#include <router/field_scene.h>
#include <router/field_worker.h>

#include <field_core/field_json.h>
#include <field_core/json.h>

using json = nlohmann::json;


namespace
{

std::string utf8( const wxString& aText )
{
    return std::string( aText.ToUTF8() );
}


json mmPoint( const VECTOR2I& aP )
{
    return json::array( { pcbIUScale.IUTomm( aP.x ), pcbIUScale.IUTomm( aP.y ) } );
}


json mmBox( const BOX2I& aBox )
{
    return json::array( { mmPoint( aBox.GetOrigin() ), mmPoint( aBox.GetEnd() ) } );
}


/// Every point of a description's JSON (shapes' points, old snaps' offsets) through aFn.
template <typename FN>
void eachPoint( json& aDef, FN aFn )
{
    if( !aDef.contains( "shapes" ) || !aDef["shapes"].is_array() )
        return;

    for( json& s : aDef["shapes"] )
    {
        if( s.contains( "points" ) && s["points"].is_array() )
        {
            for( json& p : s["points"] )
                aFn( p );
        }

        if( s.contains( "snaps" ) && s["snaps"].is_array() )
        {
            for( json& sn : s["snaps"] )
            {
                if( sn.contains( "offset" ) )
                    aFn( sn["offset"] );
            }
        }
    }
}

} // namespace


// ---- Field files ----


bool FieldDefFromFile( const std::string& aText, FIELD_DEF& aDef, wxString& aWhy )
{
    json j = json::parse( aText, nullptr, false, true );

    if( j.is_discarded() || !j.is_object() )
    {
        aWhy = wxS( "the field file is not a JSON object" );
        return false;
    }

    if( j.contains( "version" ) && j["version"].is_number()
        && j["version"].get<int>() > FIELD_DEF::VERSION )
    {
        aWhy = wxString::Format( wxS( "the field file is version %d; this KiCad reads up to %d" ),
                                 j["version"].get<int>(), FIELD_DEF::VERSION );
        return false;
    }

    const std::string units = j.value( "units", std::string( "mm" ) );

    if( units != "mm" && units != "nm" )
    {
        aWhy = wxString::Format( wxS( "units \"%s\": mm or nm" ), units );
        return false;
    }

    if( !j.contains( "shapes" ) || !j["shapes"].is_array() || j["shapes"].empty() )
    {
        aWhy = wxS( "the field file has no shapes" );
        return false;
    }

    bool        bad = false;
    std::string badWhy;

    eachPoint( j,
               [&]( json& aP )
               {
                   if( !aP.is_array() || aP.size() != 2 || !aP[0].is_number() || !aP[1].is_number() )
                   {
                       bad = true;
                       badWhy = "a point is not [x, y]: " + aP.dump();
                       return;
                   }

                   double x = aP[0].get<double>();
                   double y = aP[1].get<double>();

                   if( units == "mm" )
                   {
                       // A board is under a metre or so: larger are board units given as mm
                       if( std::abs( x ) > 10000 || std::abs( y ) > 10000 )
                       {
                           bad = true;
                           badWhy = "a point " + aP.dump() + " is over 10 m away in mm; points "
                                    "in board units (as the board file keeps them) need "
                                    "\"units\": \"nm\"";
                           return;
                       }

                       x = pcbIUScale.mmToIU( x );
                       y = pcbIUScale.mmToIU( y );
                   }

                   aP = json::array( { KiROUND( x ), KiROUND( y ) } );
               } );

    if( bad )
    {
        aWhy = wxString::FromUTF8( badWhy );
        return false;
    }

    for( const json& s : j["shapes"] )
    {
        const std::string kind = s.value( "kind", std::string( "hub" ) );

        if( kind != "hub" && kind != "stroke" )
        {
            aWhy = wxString::Format( wxS( "a shape's kind \"%s\": hub or stroke" ), kind );
            return false;
        }
    }

    j.erase( "units" );

    FIELD_DEF def;

    if( !def.FromJson( j.dump() ) )
    {
        aWhy = wxS( "the field file does not read as a field description" );
        return false;
    }

    aDef = def;
    return true;
}


json FieldDefToFile( const FIELD_DEF& aDef )
{
    json j = json::parse( aDef.ToJson() );

    eachPoint( j,
               []( json& aP )
               {
                   aP = json::array( { pcbIUScale.IUTomm( aP[0].get<int>() ),
                                       pcbIUScale.IUTomm( aP[1].get<int>() ) } );
               } );

    j["units"] = "mm";
    return j;
}


// ---- What a plan is ----


std::vector<std::string> FieldStrictPlanes( const nlohmann::json& aPlanes )
{
    std::vector<std::string> why;

    if( !aPlanes.is_array() )
        return why;

    for( const nlohmann::json& pl : aPlanes )
    {
        const size_t necks = pl.value( "necks", nlohmann::json::array() ).size();

        if( necks > 0 )
        {
            why.push_back( pl.value( "net", std::string() ) + " plane: " + std::to_string( necks )
                           + ( necks == 1 ? " neck" : " necks" )
                           + " under the board's minimum connection width" );
        }
    }

    return why;
}


json FieldRouteJson( const FIELD_SCENE& aScene, const FIELD_RESULT& aResult,
                     const FIELD_METERS& m, int aMaxProblems )
{
    json             r = json::object();
    const fp::Rules& rules = aScene.m_scene.rules;

    r["layers"] = { { "front", aScene.m_scene.layer_names[FIELD_FRONT] },
                    { "lane", aScene.m_scene.layer_names[FIELD_LANE] },
                    { "hop", aScene.m_scene.layer_names[FIELD_HOP] },
                    { "ground", aScene.m_scene.layer_names[FIELD_GROUND] } };

    if( !aScene.m_scene.power_layer.empty() )
        r["layers"]["power"] = aScene.m_scene.power_layer;

    r["stack"] = aScene.m_layers.m_powerStack ? utf8( FIELD_STACK_POWER ) : utf8( FIELD_STACK_LANES );
    r["stack_words"] = utf8( aScene.m_layers.m_stackWhy );
    r["power_net"] = utf8( aScene.m_power );
    r["rules"] = { { "track", rules.track }, { "clearance", rules.clearance },
                   { "via", rules.via }, { "drill", rules.drill }, { "edge", rules.edge },
                   { "hole_clearance", rules.hole_clearance },
                   { "pitch", rules.track + rules.clearance } };
    r["ground"] = utf8( aScene.m_ground );
    r["signals"] = (int) aScene.m_signals.size();
    r["rails"] = json::array();

    for( size_t k = 0; k < aScene.m_rails.size(); k++ )
        r["rails"].push_back( utf8( aScene.m_rails[k] ) );

    // Each rail with its width (the plane's rail on the power stack among them), and each net
    // whose class keeps a clearance larger than the rule
    r["rail_widths"] = json::array();

    for( const auto& [net, width] : m.m_rails )
        r["rail_widths"].push_back( { { "net", utf8( net ) }, { "width", width } } );

    r["net_clearances"] = json::array();

    for( const fp::NetIn& n : aScene.m_scene.nets )
    {
        if( n.clearance > 0 )
            r["net_clearances"].push_back( { { "net", n.name }, { "clearance", n.clearance } } );
    }

    r["back_terminals"] = aScene.m_backTerminals;
    r["back_obstacles"] = aScene.m_backPads;

    // Rails laid narrower where their width did not fit, and the stages not run
    r["necks"] = json::array();

    for( const FIELD_METERS::NECK& nk : m.m_necks )
    {
        r["necks"].push_back( { { "net", utf8( nk.m_net ) }, { "width", nk.m_width },
                                { "neck", nk.m_neck }, { "length", nk.m_length } } );
    }

    r["skipped"] = json::array();

    for( const wxString& s : m.m_skipped )
        r["skipped"].push_back( utf8( s ) );

    r["budget_s"] = aScene.m_scene.opt.budget_s;
    r["keep_back_clear"] = aScene.m_scene.opt.keep_back_clear;

    r["marked"] = json::array();

    for( const wxString& n : aScene.m_marked )
        r["marked"].push_back( utf8( n ) );

    r["notes"] = json::array();

    for( const wxString& n : aScene.m_notes )
        r["notes"].push_back( utf8( n ) );

    r["chart"] = aResult.m_plan.chart_name;
    r["connections"] = m.m_connections;
    r["needed"] = m.m_needed;
    r["signal_of"] = m.m_signalOf;
    r["rail_of"] = m.m_railOf;
    r["core_signal_of"] = aResult.m_plan.signal_conn_of;
    r["ground_pads"] = aResult.m_plan.ground_pads;
    r["ground_unjoined"] = aResult.m_plan.ground_unjoined;
    r["ground_fronted"] = aResult.m_plan.ground_fronted;

    // Every plane: the ground, and the power plane on the power stack (its pads joined of all)
    json planes = json::array();

    for( const FIELD_METERS::PLANE& pl : m.m_planes )
    {
        json o = { { "net", utf8( pl.m_net ) }, { "layer", utf8( pl.m_layer ) },
                   { "kind", pl.m_region ? "region" : pl.m_power ? "power" : "ground" },
                   { "pads", pl.m_pads }, { "unjoined", pl.m_unjoined },
                   { "joined", pl.m_pads - pl.m_unjoined } };

        // A region of the power layer (the planning phase): its zones, width, area, priority
        if( pl.m_region )
        {
            o["priority"] = pl.m_priority;
            o["width"] = pl.m_width;
            o["area_mm2"] = std::round( pl.m_area * 10 ) / 10;
            o["outlines"] = pl.m_outlines;
            o["holes"] = pl.m_holes;
        }
        else if( pl.m_holes > 0 )
        {
            o["holes"] = pl.m_holes;   // the background's plugs
        }

        // The self-check's necks in its pour (each a "plane neck" problem: under the board's
        // minimum connection width) and its thin places (from that up to the zone's least width:
        // KiCad passes them, a note): where and how wide
        auto places = []( const std::vector<std::pair<VECTOR2D, double>>& aList ) -> json
                      {
                          json list = json::array();

                          for( const auto& [at, w] : aList )
                          {
                              list.push_back( { { "at", { std::round( at.x * 1000 ) / 1000,
                                                          std::round( at.y * 1000 ) / 1000 } },
                                                { "width", std::round( w * 1000 ) / 1000 } } );
                          }

                          return list;
                      };

        if( !pl.m_necks.empty() )
            o["necks"] = places( pl.m_necks );

        if( !pl.m_thin.empty() )
            o["thin"] = places( pl.m_thin );

        // The power layer's planes the core self-checked (filled as KiCad will): its pads' joined
        // groups (1: all joined) and the zones' least width it filled with
        if( pl.m_pieces > 0 )
        {
            o["pieces"] = pl.m_pieces;
            o["min_width"] = pl.m_minWidth;
        }

        if( !pl.m_note.IsEmpty() )
            o["note"] = utf8( pl.m_note );

        planes.push_back( o );
    }

    r["planes"] = planes;

    // Rails the planning phase wanted on the power layer but routed as tracks; on the other
    // stack, the wide rails that want a power layer
    r["rails_as_tracks"] = json::array();

    for( const FIELD_METERS::TRACKED& t : m.m_railsAsTracks )
        r["rails_as_tracks"].push_back( { { "net", utf8( t.m_net ) }, { "why", utf8( t.m_why ) } } );

    if( !m.m_wideRails.IsEmpty() )
        r["wide_rails"] = utf8( m.m_wideRails );

    r["plane_nets"] = aScene.m_scene.plane_nets;
    r["track_nets"] = aScene.m_scene.track_nets;
    r["room"] = { { "lanes_used", m.m_lanesUsed }, { "lanes_room", m.m_lanesRoom },
                  { "hops_used", m.m_hopsUsed }, { "hops_room", m.m_hopsRoom } };
    r["tracks"] = m.m_tracks;
    r["vias"] = m.m_vias;
    r["planner_reused"] = aResult.m_reused;
    r["plan_s"] = aResult.m_seconds;
    r["warm"] = aResult.m_warm;
    r["plane"] = { { "removed_pct", m.m_planeCutPct }, { "longest_slot_mm", m.m_planeSlotMm },
                   { "layer", utf8( m.m_planeLayer ) } };

    if( m.m_planeSlot.GetWidth() > 0 || m.m_planeSlot.GetHeight() > 0 )
        r["plane"]["slot_box"] = mmBox( m.m_planeSlot );

    r["joins"] = m.m_joins;
    r["joins_rounded"] = m.m_joinsRounded;
    r["copper_unjoined"] = m.m_copperUnjoined;

    json timing = json::object();

    for( const auto& [phase, secs] : aResult.m_plan.timing )
        timing[phase] = secs;

    r["timing_s"] = timing;

    auto where = []( json& aOut, const BOX2I& aBox )
                 {
                     if( aBox.GetWidth() > 0 || aBox.GetHeight() > 0 )
                     {
                         aOut["at"] = mmPoint( aBox.GetCenter() );
                         aOut["box"] = mmBox( aBox );
                     }
                 };

    json left = json::array();

    for( const FIELD_METERS::LEFT& l : m.m_leftOut )
    {
        json o = { { "net", utf8( l.m_net ) }, { "reason", utf8( l.m_reason ) },
                   { "missing", l.m_missing } };
        where( o, l.m_box );
        left.push_back( o );
    }

    for( const FIELD_METERS::LEFT& l : m.m_stuckPads )
    {
        json o = { { "net", utf8( l.m_net ) }, { "reason", utf8( l.m_reason ) },
                   { "pad", utf8( l.m_ref + wxS( "." ) + l.m_pad ) } };
        where( o, l.m_box );
        left.push_back( o );
    }

    r["left_out"] = left;

    // A field's: its shapes, the problems, the bands
    r["field"] = aResult.m_shapes.m_field;
    r["shapes"] = aResult.m_shapes.m_field ? (int) aResult.m_shapes.m_spec.shapes.size() : 1;
    r["blend"] = aResult.m_shapes.m_field ? aResult.m_shapes.m_spec.blend : 0.0;

    json                       problems = json::array();
    std::map<std::string, int> kinds;

    for( const FIELD_METERS::PROBLEM& p : m.m_problems )
    {
        kinds[utf8( p.m_kind )] += std::max( 1, p.m_count );

        if( aMaxProblems <= 0 || (int) problems.size() < aMaxProblems )
        {
            json q = { { "kind", utf8( p.m_kind ) }, { "what", utf8( p.m_what ) } };

            // Where a click in the pane zooms to (mm), when it is somewhere
            if( p.m_box.GetWidth() > 0 || p.m_box.GetHeight() > 0 )
                q["box"] = mmBox( p.m_box );

            problems.push_back( q );
        }
    }

    r["problems"] = problems;
    r["problem_kinds"] = kinds;

    json bands = json::array();

    auto crossings = []( const fp::BandReport& b )
                     {
                         json a = json::array();

                         for( const fp::BandCrossing& c : b.crossings )
                             a.push_back( { { "over", c.over }, { "under", c.under },
                                            { "at", { c.at.x, c.at.y } } } );

                         return a;
                     };

    auto swaps = []( const std::vector<fp::PinSwap>& v )
                 {
                     json a = json::array();

                     for( const fp::PinSwap& w : v )
                         a.push_back( { { "kind", w.kind }, { "ref", w.ref },
                                        { "pins", { w.pin_a, w.pin_b } },
                                        { "nets", { w.net_a, w.net_b } },
                                        { "removes", w.removes }, { "after", w.after } } );

                     return a;
                 };

    for( const fp::BandReport& b : aResult.m_plan.bands )
    {
        bands.push_back( { { "band", b.band }, { "from", b.from }, { "to", b.to },
                           { "lanes", b.lanes }, { "pitch", b.pitch },
                           { "peel_deg", { b.alpha_plus, b.alpha_minus } },
                           { "arc_r", { b.r_min, b.r_max } },
                           { "hub_order_crossings", b.hub_order_crossings },
                           { "fan_order_crossings", b.fan_order_crossings },
                           { "crossings", crossings( b ) },
                           { "swaps", swaps( b.swaps ) },
                           { "swap_plan", swaps( b.swap_plan ) },
                           { "crossings_after_plan", b.crossings_after_plan },
                           { "peeled", b.peeled },
                           { "notes", b.notes } } );
    }

    r["bands"] = bands;
    r["band_lines"] = json::array();

    for( const wxString& line : m.m_bands )
        r["band_lines"].push_back( utf8( line ) );

    int signalLeft = 0;
    int railLeft = 0;

    for( const FIELD_METERS::LEFT& l : m.m_leftOut )
    {
        if( std::find( aScene.m_signals.begin(), aScene.m_signals.end(), l.m_net )
            != aScene.m_signals.end() )
        {
            signalLeft += l.m_missing;
        }
        else if( std::find( aScene.m_rails.begin(), aScene.m_rails.end(), l.m_net )
                 != aScene.m_rails.end() )
        {
            railLeft += l.m_missing;
        }
    }

    // The parts the plan moved, each in words ("R1 moved 0.5 mm down: lands MCU_USB_DM")
    json moves = json::array();

    for( const fp::Move& mv : aResult.m_plan.moves )
    {
        moves.push_back( { { "ref", mv.ref }, { "dx", mv.dx }, { "dy", mv.dy },
                           { "rotate", mv.rotate }, { "reason", mv.reason },
                           { "words", utf8( FieldMoveWords( mv ) ) } } );
    }

    r["moves"] = moves;
    r["signal_missing"] = signalLeft;
    r["rail_missing"] = railLeft;
    return r;
}


// ---- Route ----


std::vector<FOOTPRINT*> FieldApplyMoves( BOARD* aBoard, const std::vector<fp::Move>& aMoves,
                                         BOARD_COMMIT* aCommit )
{
    std::vector<FOOTPRINT*> moved;

    for( const fp::Move& mv : aMoves )
    {
        FOOTPRINT* foot = aBoard->FindFootprintByReference( wxString::FromUTF8( mv.ref ) );

        if( !foot )
            continue;

        if( aCommit )
            aCommit->Modify( foot );

        foot->Move( VECTOR2I( pcbIUScale.mmToIU( mv.dx ), pcbIUScale.mmToIU( mv.dy ) ) );

        if( mv.rotate != 0 )
            foot->Rotate( foot->GetPosition(), EDA_ANGLE( mv.rotate, DEGREES_T ) );

        moved.push_back( foot );
    }

    return moved;
}


void FieldReplaceCopper( BOARD* aBoard, PCB_ROUTE_FIELD* aField,
                         const std::vector<BOARD_ITEM*>& aNew )
{
    for( BOARD_ITEM* old : aField->Built() )
    {
        aField->RemoveItem( old );
        aBoard->Remove( old );
        delete old;
    }

    for( BOARD_ITEM* item : aNew )
    {
        aBoard->Add( item, ADD_MODE::APPEND );
        aField->AddItem( item );
    }

    aBoard->BuildConnectivity();
}


FIELD_ROUTED FieldRoute( BOARD* aBoard, const FIELD_DEF& aDef, PCB_ROUTE_FIELD* aField,
                         std::unique_ptr<fp::Planner>& aPlanner, std::string& aPlannerKey,
                         const FIELD_ROUTE_OPTIONS& aOptions )
{
    FIELD_ROUTED         out;
    const std::set<KIID> own = aField ? aField->CopperIds() : std::set<KIID>();
    FIELD_DEF            def = aDef;

    auto scene = std::make_shared<FIELD_SCENE>();

    if( !FieldBuildScene( aBoard, def, own, *scene ) )
    {
        out.m_why = utf8( scene->m_why );
        return out;
    }

    std::shared_ptr<FIELD_RESULT> result = FIELD_WORKER::PlanNow( scene, scene->m_shapes,
                                                                  aPlanner, aPlannerKey, false,
                                                                  aOptions.m_trace,
                                                                  aOptions.m_progress );

    if( !result->Ok() )
    {
        out.m_why = "the planner stopped: " + result->m_error;
        return out;
    }

    // The self-check before commit, as the tool's Route runs it
    fp::Plan  plan = result->m_plan;
    const int unjoined = FieldSelfCheck( plan, *scene );
    result->m_plan = plan;

    const FIELD_METERS meters = FieldMeters( result->m_plan, *scene, aBoard, &result->m_shapes );

    out.m_report = FieldRouteJson( *scene, *result, meters, aOptions.m_maxProblems );
    out.m_report["self_check_unjoined"] = unjoined;

    // The scene and plan as the core has them (the scene with the shapes planned on)
    if( aOptions.m_planJson || aOptions.m_sceneJson )
    {
        fp::Scene planned = scene->m_scene;
        planned.field = result->m_shapes.m_field ? result->m_shapes.m_spec : fp::FieldSpec();
        planned.chart = result->m_shapes.m_chart;

        if( aOptions.m_planJson )
            out.m_planJson = js::dump( fp::plan_to_json( result->m_plan, planned ), 1 );

        if( aOptions.m_sceneJson )
            out.m_sceneJson = fp::scene_json_text( planned );
    }

    std::vector<BOARD_ITEM*> made = FieldMakeCopper( result->m_plan, *scene, aBoard );

    // The power layer's regions (the planning phase): the field's own zones, replacing a
    // previous run's
    json regions = json::array();

    for( ZONE* zone : FieldRegionZones( result->m_plan, aBoard, own,
                                                scene->m_scene.rules.clearance ) )
    {
        regions.push_back( { { "net", utf8( zone->GetNetname() ) },
                             { "layer", utf8( aBoard->GetLayerName( zone->GetLayer() ) ) },
                             { "priority", zone->GetAssignedPriority() } } );
        made.push_back( zone );
    }

    out.m_report["region_zones"] = regions;

    // The planes the board has no zone for (the power plane, or a ground never poured): a zone
    // each over the board, the board's own (not the field's copper)
    json zonesAdded = json::array();

    for( ZONE* zone : FieldPlaneZones( result->m_plan, aBoard,
                                               scene->m_scene.rules.clearance ) )
    {
        zonesAdded.push_back( { { "net", utf8( zone->GetNetname() ) },
                                { "layer", utf8( aBoard->GetLayerName( zone->GetLayer() ) ) } } );
        aBoard->Add( zone, ADD_MODE::APPEND );
    }

    out.m_report["zones_added"] = zonesAdded;

    if( !aField )
    {
        aField = new PCB_ROUTE_FIELD( aBoard );
        aField->SetName( wxS( "Field" ) );
        aBoard->Add( aField, ADD_MODE::APPEND );
    }

    char digest[24];
    snprintf( digest, sizeof digest, "%016llx", (unsigned long long) result->m_plan.digest );

    // The plan is the moved board's: its parts go where it has them first
    FieldApplyMoves( aBoard, result->m_plan.moves );

    aField->SetDef( def );
    FieldReplaceCopper( aBoard, aField, made );
    aField->TakeBuilt( meters, digest, aBoard );

    out.m_report["items"] = (int) made.size();
    out.m_report["ok"] = true;
    out.m_field = aField;
    out.m_ok = true;
    return out;
}


// ---- DRC ----


int FieldRefillZones( BOARD* aBoard )
{
    std::vector<ZONE*> toFill;
    int                copper = 0;

    for( ZONE* zone : aBoard->Zones() )
    {
        toFill.push_back( zone );
        copper += zone->GetIsRuleArea() ? 0 : 1;
    }

    aBoard->IncrementTimeStamp();   // caches cleared

    ZONE_FILLER filler( aBoard, nullptr );
    filler.Fill( toFill, false, nullptr );

    aBoard->BuildConnectivity();
    return copper;
}


json FieldDrcJson( BOARD* aBoard, const FIELD_DEF& aDef, const PCB_ROUTE_FIELD* aField )
{
    json                       r = json::object();
    BOARD_DESIGN_SETTINGS&     bds = aBoard->GetDesignSettings();
    std::map<std::string, int> errors;
    std::map<std::string, int> unconnected;
    std::set<std::string>      unconnectedNets;
    std::map<std::string, int> unconnectedByNet;
    int                        warnings = 0;
    json                       ours = json::array();
    json                       listed = json::array();
    const std::set<KIID>       own = aField ? aField->CopperIds() : std::set<KIID>();
    const std::set<KIID>       none;

    // The class of each net as the field took it
    FIELD_SCENE                     scene;
    std::map<wxString, std::string> classes;

    FieldBuildScene( aBoard, aDef, aField ? own : none, scene );

    for( const wxString& n : scene.m_signals )
        classes[n] = "signal";

    for( const wxString& n : scene.m_rails )
        classes[n] = "rail";

    if( !scene.m_ground.IsEmpty() )
        classes[scene.m_ground] = "ground";

    if( !scene.m_power.IsEmpty() )
        classes[scene.m_power] = "plane";

    // A rail given a region of the power layer reaches it as a plane does: its pads are not
    // among the rails' connections
    std::set<wxString> regionNets;

    if( aField )
    {
        for( const BOARD_ITEM* zone : aField->Regions() )
        {
            const wxString net = static_cast<const ZONE*>( zone )->GetNetname();

            if( classes.count( net ) && classes[net] == "rail" )
                regionNets.insert( net );

            classes[net] = "plane";
        }
    }

    int regionConns = 0;

    for( const wxString& net : regionNets )
    {
        int pads = 0;

        for( const FOOTPRINT* foot : aBoard->Footprints() )
        {
            for( const PAD* pad : foot->Pads() )
                pads += pad->GetNetname() == net ? 1 : 0;
        }

        regionConns += std::max( 0, pads - 1 );
    }

    auto classOf = [&]( const wxString& aNet ) -> std::string
                   {
                       auto it = classes.find( aNet );
                       return it == classes.end() ? "other" : it->second;
                   };

    if( !bds.m_DRCEngine )
    {
        r["ok"] = false;
        r["why"] = "the board has no DRC engine";
        return r;
    }

    bds.m_DRCEngine->SetViolationHandler(
            [&]( const std::shared_ptr<DRC_ITEM>& aItem, const VECTOR2I& aPos, int aLayer,
                 const std::function<void( PCB_MARKER* )>& aPathGenerator )
            {
                const SEVERITY severity = bds.GetSeverity( aItem->GetErrorCode() );

                if( aItem->GetErrorCode() == DRCE_UNCONNECTED_ITEMS )
                {
                    BOARD_ITEM* item = aBoard->ResolveItem( aItem->GetMainItemID(), true );

                    if( BOARD_CONNECTED_ITEM* c = dynamic_cast<BOARD_CONNECTED_ITEM*>( item ) )
                    {
                        unconnected[classOf( c->GetNetname() )]++;
                        unconnectedNets.insert( utf8( c->GetNetname() ) );
                        unconnectedByNet[utf8( c->GetNetname() )]++;
                    }
                    else
                    {
                        unconnected["other"]++;
                    }

                    return;
                }

                if( severity == RPT_SEVERITY_WARNING )
                    warnings++;

                if( severity != RPT_SEVERITY_ERROR )
                    return;

                const std::string kind = utf8( aItem->GetSettingsKey() );
                bool              field = false;

                errors[kind]++;

                for( const KIID& id : { aItem->GetMainItemID(), aItem->GetAuxItemID() } )
                    field |= own.count( id ) > 0;

                json v = { { "kind", kind }, { "words", utf8( aItem->GetErrorMessage( false ) ) },
                           { "at", mmPoint( aPos ) } };

                if( field && ours.size() < 30 )
                    ours.push_back( v );

                if( listed.size() < 100 )
                {
                    v["field_copper"] = field;
                    listed.push_back( v );
                }
            } );

    bds.m_DRCEngine->RunTests( EDA_UNITS::MM, true, false );
    bds.m_DRCEngine->ClearViolationHandler();

    int total = 0;

    for( const auto& [k, n] : errors )
        total += n;

    int unconnectedTotal = 0;

    for( const auto& [k, n] : unconnected )
        unconnectedTotal += n;

    r["errors"] = total;
    r["by_kind"] = errors;
    r["warnings"] = warnings;
    r["violations"] = listed;
    r["unconnected"] = unconnected;
    r["unconnected_total"] = unconnectedTotal;
    r["unconnected_nets"] = unconnectedNets;
    r["unconnected_by_net"] = unconnectedByNet;
    r["field_copper"] = ours;

    // Connections made, per class, as KiCad counts them (what is left unconnected)
    if( aField )
    {
        r["signal_connected"] = scene.m_signalOf - unconnected["signal"];
        r["signal_of"] = scene.m_signalOf;
        r["rail_connected"] = scene.m_railOf - regionConns - unconnected["rail"];
        r["rail_of"] = scene.m_railOf - regionConns;
    }

    return r;
}


json FieldPlaneMatch( json& aRoute, const json& aDrc )
{
    json       out = json::array();
    const json byNet = aDrc.value( "unconnected_by_net", json::object() );

    if( !aRoute.contains( "planes" ) || !aRoute["planes"].is_array() )
        return out;

    for( json& pl : aRoute["planes"] )
    {
        const int pieces = pl.value( "pieces", 0 );

        if( pieces <= 0 )
            continue;

        const std::string net = pl.value( "net", std::string() );
        const int         kicad = byNet.value( net, 0 );
        const bool        match = pieces - 1 == kicad;

        pl["kicad_unconnected"] = kicad;
        pl["plane_match"] = match;
        out.push_back( { { "net", net }, { "pieces", pieces }, { "kicad_unconnected", kicad },
                         { "match", match } } );

        if( !match )
        {
            char words[256];
            snprintf( words, sizeof words,
                      "%s: the plan's self-check has it in %d piece%s (%d unconnected), KiCad's "
                      "fill leaves %d unconnected",
                      net.c_str(), pieces, pieces == 1 ? "" : "s", pieces - 1, kicad );

            if( !aRoute.contains( "problems" ) || !aRoute["problems"].is_array() )
                aRoute["problems"] = json::array();

            aRoute["problems"].push_back( { { "kind", "plane match" }, { "what", words } } );
            if( !aRoute["problem_kinds"].is_object() )
                aRoute["problem_kinds"] = json::object();

            aRoute["problem_kinds"]["plane match"] =
                    aRoute["problem_kinds"].value( "plane match", 0 ) + 1;
        }
    }

    return out;
}
