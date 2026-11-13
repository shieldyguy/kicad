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

/**
 * FieldDrive: Route Field without its window (guide: FIELD_DRIVE.md).  A JSON job opens a
 * board, sets the layer roles and settings, drops a hub or draws a stroke (through the same
 * FIELD_EDITOR the tool uses), routes (the same scene, planner and copper as the tool's Route),
 * runs DRC with the zones refilled, moves parts and changes nets (the field plans again as the
 * generator tool would), saves, and reports.
 *
 *     FIELD_JOB=/abs/job.json [FIELD_OUT=/abs/dir] qa_pcbnew --run_test=FieldDrive/Job
 */

#include <qa_utils/wx_utils/unit_test_utils.h>

#include <board.h>
#include <board_design_settings.h>
#include <connectivity/connectivity_data.h>
#include <drc/drc_engine.h>
#include <drc/drc_item.h>
#include <footprint.h>
#include <netinfo.h>
#include <pad.h>
#include <pcb_track.h>
#include <pcb_io/kicad_sexpr/pcb_io_kicad_sexpr.h>
#include <pcbnew_utils/board_file_utils.h>
#include <pcbnew_utils/board_test_utils.h>
#include <settings/settings_manager.h>
#include <trigo.h>
#include <zone.h>

#include <generators/pcb_route_field.h>
#include <generators/route_field_run.h>
#include <jobs/job_pcb_route_field.h>
#include <cli/exit_codes.h>
#include <pcbnew_jobs_handler.h>
#include <router/field_def.h>
#include <router/field_scene.h>
#include <router/field_settings.h>
#include <router/field_worker.h>

#include <field_core/field_json.h>

#include <nlohmann/json.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <functional>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include <unistd.h>

namespace
{

using json = nlohmann::json;
namespace fs = std::filesystem;


std::string utf8( const wxString& aText )
{
    return std::string( aText.ToUTF8() );
}


VECTOR2I fromMm( double aX, double aY )
{
    return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
}


json mmPoint( const VECTOR2I& aP )
{
    return json::array( { pcbIUScale.IUTomm( aP.x ), pcbIUScale.IUTomm( aP.y ) } );
}


VECTOR2I jsonMm( const json& aJ )
{
    return fromMm( aJ.at( 0 ).get<double>(), aJ.at( 1 ).get<double>() );
}


fs::path resolve( const std::string& aPath, const fs::path& aBase )
{
    fs::path p( aPath );
    return p.is_absolute() ? p : aBase / p;
}


struct MALFORMED : public std::runtime_error
{
    using std::runtime_error::runtime_error;
};


/// A JSON file with // comments.
json loadJobText( const fs::path& aFile )
{
    std::ifstream in( aFile );

    if( !in )
        throw MALFORMED( "cannot read " + aFile.string() );

    std::stringstream ss;
    ss << in.rdbuf();
    return json::parse( ss.str(), nullptr, true, true );
}


class FIELD_DRIVE
{
public:
    /// Run aJob; the out folder is aOut (else FIELD_OUT, else the job's, else beside it).
    bool Run( const fs::path& aJob, const std::optional<fs::path>& aOut = std::nullopt )
    {
        m_job = loadJobText( aJob );
        m_base = aJob.parent_path();

        if( aOut )
            m_outDir = *aOut;
        else if( const char* env = std::getenv( "FIELD_OUT" ) )
            m_outDir = env;
        else if( m_job.contains( "out_dir" ) )
            m_outDir = resolve( m_job["out_dir"].get<std::string>(), m_base );
        else
            m_outDir = m_base / ( "field_drive_" + aJob.stem().string() );

        fs::create_directories( m_outDir );

        if( !m_job.contains( "board" ) )
            throw MALFORMED( "the job names no board" );

        if( !loadBoard( resolve( m_job["board"].get<std::string>(), m_base ) ) )
            return false;

        if( m_job.contains( "layers" ) )
            setLayers( m_job["layers"] );

        if( m_job.contains( "settings" ) )
            setSettings( m_job["settings"] );

        json steps = json::array();

        for( const json& step : m_job.value( "steps", json::array() ) )
        {
            json result = runStep( step );
            BOOST_TEST_MESSAGE( "field step " << step.dump() << " -> "
                                << ( result.value( "ok", false ) ? "ok" : result.value( "why", std::string( "?" ) ) ) );
            steps.push_back( { { "step", step }, { "result", result } } );
        }

        m_status["steps"] = steps;

        if( m_job.contains( "out_board" ) )
            saveBoard( resolve( m_job["out_board"].get<std::string>(), m_outDir ) );

        m_status["field"] = fieldStatus();
        std::ofstream( m_outDir / "status.json" ) << m_status.dump( 1 ) << "\n";
        return true;
    }

    const json&     Status() const { return m_status; }
    BOARD*          Board() const { return m_board.get(); }
    PCB_ROUTE_FIELD* Field() const { return m_field; }
    const fs::path& OutDir() const { return m_outDir; }
    const fs::path& OutBoard() const { return m_outBoard; }

    json Step( size_t aIndex ) const { return m_status["steps"].at( aIndex )["result"]; }

private:
    bool loadBoard( const fs::path& aPath )
    {
        fs::path pro = aPath;
        fs::path dru = aPath;

        pro.replace_extension( ".kicad_pro" );
        dru.replace_extension( ".kicad_dru" );
        m_boardPath = aPath;

        if( fs::exists( pro ) )
            m_settingsManager.LoadProject( wxString::FromUTF8( pro.string() ) );

        m_board = KI_TEST::ReadBoardFromFileOrStream( aPath.string() );

        if( !m_board )
            throw MALFORMED( "cannot load the board " + aPath.string() );

        if( fs::exists( pro ) )
            m_board->SetProject( &m_settingsManager.Prj() );

        auto drc = std::make_shared<DRC_ENGINE>( m_board.get(), &m_board->GetDesignSettings() );

        drc->InitEngine( fs::exists( dru ) ? wxFileName( wxString::FromUTF8( dru.string() ) )
                                           : wxFileName() );
        m_board->GetDesignSettings().m_DRCEngine = drc;
        m_board->BuildListOfNets();
        m_board->BuildConnectivity();

        for( PCB_GENERATOR* gen : m_board->Generators() )
        {
            if( PCB_ROUTE_FIELD* field = dynamic_cast<PCB_ROUTE_FIELD*>( gen ) )
            {
                m_field = field;
                m_def = field->Def();

                // An old save's parts, converted once (as the tool and a replan do)
                FieldMigrate( m_def, m_board.get() );
            }
        }

        return true;
    }

    void setLayers( const json& aJ )
    {
        FIELD_SETTINGS& st = m_def.m_settings;

        st.m_front = wxString::FromUTF8( aJ.value( "front", utf8( st.m_front ) ) );
        st.m_ground = wxString::FromUTF8( aJ.value( "ground", utf8( st.m_ground ) ) );
        st.m_lane = wxString::FromUTF8( aJ.value( "lane", utf8( st.m_lane ) ) );
        st.m_hop = wxString::FromUTF8( aJ.value( "hop", utf8( st.m_hop ) ) );
    }

    void setSettings( const json& aJ )
    {
        FIELD_SETTINGS& st = m_def.m_settings;

        for( const auto& [key, value] : aJ.items() )
        {
            if( key == "pitch" ) st.m_pitch = value.get<double>();
            else if( key == "track" ) st.m_track = value.get<double>();
            else if( key == "clearance" ) st.m_clearance = value.get<double>();
            else if( key == "via" ) st.m_via = value.get<double>();
            else if( key == "drill" ) st.m_drill = value.get<double>();
            else if( key == "min_radius" ) st.m_minRadius = value.get<double>();
            else if( key == "hub_radius" ) st.m_hubRadius = value.get<double>();
            else if( key == "bend_radius" ) st.m_bendRadius = value.get<double>();
            else if( key == "marked_nets" ) st.m_markedNets = wxString::FromUTF8( value.get<std::string>() );
            else if( key == "marked_classes" ) st.m_markedClasses = wxString::FromUTF8( value.get<std::string>() );
            else if( key == "rounds" ) st.m_rounds = value.get<int>();
            else if( key == "move_parts" ) st.m_moveParts = value.get<bool>();
            else if( key == "budget_s" ) st.m_budget = value.get<double>();
            else if( key == "keep_back_clear" ) st.m_keepBackClear = value.get<bool>();
            else if( key == "stack" ) st.m_stack = wxString::FromUTF8( value.get<std::string>() );
            else if( key == "power_net" ) st.m_powerNet = wxString::FromUTF8( value.get<std::string>() );
            else if( key == "plane_nets" ) st.m_planeNets = wxString::FromUTF8( value.get<std::string>() );
            else if( key == "track_nets" ) st.m_trackNets = wxString::FromUTF8( value.get<std::string>() );
            else if( key == "plane_grow" ) st.m_planeGrow = value.get<double>();
            else if( key == "plane_neck" ) st.m_planeNeck = value.get<double>();
            else if( key == "plane_min_width" ) st.m_planeMinWidth = value.get<double>();
            else if( key == "plane_background_width" ) st.m_planeBackgroundWidth = value.get<double>();
            else if( key == "plane_bridge" ) st.m_planeBridge = value.get<double>();
            else if( key == "plane_sliver" ) st.m_planeSliver = value.get<double>();
            else if( key == "plane_close" ) st.m_planeClose = value.get<double>();
            else if( key == "plane_antipad_gap" ) st.m_planeAntipadGap = value.get<double>();
            else if( key == "rail_widths" )
            {
                st.m_railWidths.clear();

                for( const auto& [net, w] : value.items() )
                    st.m_railWidths[wxString::FromUTF8( net )] = w.get<double>();
            }
            else
                throw MALFORMED( "unknown setting " + key );
        }
    }

    /// A shape's own settings from a job ({"round": true, "inner": 8.5, ...}; lengths in mm).
    void setShape( FIELD_SHAPE& aShape, const json& aJ )
    {
        for( const auto& [key, value] : aJ.items() )
        {
            if( key == "id" || key == "points" ) continue;
            else if( key == "round" )
            {
                // true, or [first end, last end]
                if( value.is_array() )
                {
                    aShape.m_roundStart = value.at( 0 ).get<bool>();
                    aShape.m_roundEnd = value.at( 1 ).get<bool>();
                }
                else
                {
                    aShape.m_roundStart = aShape.m_roundEnd = value.get<bool>();
                }
            }
            else if( key == "fan" ) aShape.m_fan = value.get<double>();
            else if( key == "band" )
            {
                // The band's nets by name (an empty list: no band)
                aShape.m_bandNets.clear();

                for( const json& n : value )
                    aShape.m_bandNets.push_back( wxString::FromUTF8( n.get<std::string>() ) );
            }
            else if( key == "peels" )
            {
                // [{"nets": [...], "approach": 0.6}, ...]
                aShape.m_peels.clear();

                for( const json& pj : value )
                {
                    FIELD_PEEL peel;
                    peel.m_approach = pj.value( "approach", peel.m_approach );

                    for( const json& n : pj.value( "nets", json::array() ) )
                        peel.m_nets.push_back( wxString::FromUTF8( n.get<std::string>() ) );

                    aShape.m_peels.push_back( peel );
                }
            }
            else if( key == "bend" ) aShape.m_bend = value.get<double>();
            else if( key == "inner" ) aShape.m_inner = value.get<double>();
            else if( key == "strength" ) aShape.m_strength = value.get<double>();
            else if( key == "band_pitch" ) aShape.m_bandPitch = value.get<double>();
            else if( key == "ring_pitch" ) aShape.m_ringPitch = value.get<double>();
            else if( key == "first_ring" ) aShape.m_firstRing = value.get<double>();
            else if( key == "peel" ) aShape.m_peel = value.get<double>();
            else if( key == "approach" ) aShape.m_approach = value.get<double>();
            else throw MALFORMED( "unknown shape setting " + key );
        }
    }

    json runStep( const json& aStep )
    {
        json r = json::object();

        if( !aStep.is_object() || aStep.size() != 1 )
            throw MALFORMED( "a step is an object with one key: " + aStep.dump() );

        const std::string key = aStep.begin().key();
        const json&       arg = aStep.begin().value();
        FIELD_EDITOR      editor( m_def );

        auto fail = [&]( const std::string& aWhy )
                    {
                        r["ok"] = false;
                        r["why"] = aWhy;
                        return r;
                    };

        if( key == "layers" )
        {
            setLayers( arg );
        }
        else if( key == "settings" )
        {
            setSettings( arg );
        }
        else if( key == "hub" )
        {
            if( arg.is_string() )
            {
                FOOTPRINT* foot = m_board->FindFootprintByReference( wxString::FromUTF8( arg.get<std::string>() ) );

                if( !foot )
                    return fail( "no footprint " + arg.get<std::string>() );

                // At the part's place (it stays there: shapes do not belong to parts)
                editor.DropHub( foot->GetPosition() );
            }
            else
            {
                editor.DropHub( jsonMm( arg ) );
            }

            const FIELD_SHAPE& hub = m_def.m_shapes.back();

            r["id"] = utf8( hub.m_id );
            r["at"] = mmPoint( hub.m_points.front() );
            r["shapes"] = (int) m_def.m_shapes.size();
        }
        else if( key == "stroke" )
        {
            // {"stroke": [[x,y], ...]} or {"stroke": {"points": [...], "round": ...,
            // "band": ["NET", ...], ...}}: clicked in order, Enter.  The first click on a hub's
            // handle pulls a tail out of it; a tail's band carries the nets named
            const json pts = arg.is_object() ? arg.value( "points", json::array() ) : arg;

            if( !pts.is_array() || pts.size() < 2 )
                throw MALFORMED( "a stroke has two points or more" );

            for( size_t k = 0; k < pts.size(); k++ )
                editor.PenClick( jsonMm( pts[k] ) );

            if( !editor.PenFinish() )
                return fail( "the stroke has fewer than two points" );

            FIELD_SHAPE& stroke = m_def.m_shapes[editor.Selected()];

            if( arg.is_object() )
            {
                setShape( stroke, arg );
                m_def.Tidy();
            }

            r["id"] = utf8( stroke.m_id );
            r["tail_of"] = utf8( stroke.m_from );
            r["band"] = stroke.IsBand();
            r["band_nets"] = json::array();

            for( const wxString& net : stroke.m_bandNets )
                r["band_nets"].push_back( utf8( net ) );
            r["shapes"] = (int) m_def.m_shapes.size();
        }
        else if( key == "shape" )
        {
            // {"shape": {"id": "hub1", "inner": 8.5, ...}}: a shape's settings, as the pane sets
            const int k = m_def.Find( wxString::FromUTF8( arg.value( "id", std::string() ) ) );

            if( k < 0 )
                return fail( "no shape " + arg.value( "id", std::string() ) );

            setShape( m_def.m_shapes[k], arg );
            m_def.Tidy();
            r["band"] = m_def.m_shapes[k].IsBand();
        }
        else if( key == "blend" )
        {
            m_def.m_blend = arg.get<double>();
        }
        else if( key == "band" )
        {
            // {"id": "stroke1", "nets": [...]}: J with those nets' pads selected (an empty list:
            // J with nothing selected on a band, the band gone)
            const int k = m_def.Find( wxString::FromUTF8( arg.value( "id", std::string() ) ) );

            if( k < 0 )
                return fail( "no shape " + arg.value( "id", std::string() ) );

            std::vector<wxString> nets;

            for( const json& n : arg.value( "nets", json::array() ) )
                nets.push_back( wxString::FromUTF8( n.get<std::string>() ) );

            if( !editor.SetBand( k, nets ) )
                return fail( "the shape cannot have a band" );

            r["band"] = m_def.m_shapes[k].IsBand();
        }
        else if( key == "toggle_round" || key == "delete_shape" )
        {
            const int k = m_def.Find( wxString::FromUTF8( arg.get<std::string>() ) );

            if( k < 0 )
                return fail( "no shape " + arg.get<std::string>() );

            if( key == "toggle_round" && !editor.ToggleRound( k ) )
                return fail( "a hub has no ends" );
            else if( key == "delete_shape" )
                editor.DeleteShape( k );

            r["shapes"] = (int) m_def.m_shapes.size();
        }
        else if( key == "move_shape" )
        {
            // ["stroke1", dx, dy]
            const int k = m_def.Find( wxString::FromUTF8( arg.at( 0 ).get<std::string>() ) );

            if( k < 0 )
                return fail( "no shape " + arg.at( 0 ).get<std::string>() );

            editor.MoveShape( k, fromMm( arg.at( 1 ).get<double>(), arg.at( 2 ).get<double>() ) );
        }
        else if( key == "move_point" )
        {
            // [shape, index, x, y]
            const VECTOR2I at = fromMm( arg.at( 2 ).get<double>(), arg.at( 3 ).get<double>() );
            editor.MovePoint( arg.at( 0 ).get<int>(), arg.at( 1 ).get<int>(), at );
        }
        else if( key == "peel" )
        {
            // {"band": "stroke1", "nets": [...], "approach": 0.6}: Shift+J on a pad of each net
            // named, with the band selected: that net peels off on the way (or rides again)
            const std::string bandId = arg.value( "band", std::string() );
            const int         k = m_def.Find( wxString::FromUTF8( bandId ) );

            if( k < 0 )
                return fail( "no shape " + bandId );

            for( const json& n : arg.value( "nets", json::array() ) )
            {
                if( !editor.TogglePeelNet( k, wxString::FromUTF8( n.get<std::string>() ) ) )
                    return fail( "no peel: " + bandId + " is not a band, or "
                                 + n.get<std::string>() + " is not one of its nets" );
            }

            int peeled = 0;

            for( FIELD_PEEL& peel : m_def.m_shapes[k].m_peels )
            {
                peel.m_approach = arg.value( "approach", peel.m_approach );
                peeled += (int) peel.m_nets.size();
            }

            r["on"] = peeled > 0;
            r["peeled"] = peeled;
        }
        else if( key == "drag" )
        {
            return drag( r, arg );
        }
        else if( key == "route" )
        {
            return route( r );
        }
        else if( key == "drc" )
        {
            if( arg.is_object() && arg.value( "refill_zones", false ) )
                refill( r );

            drc( r );
        }
        else if( key == "move_footprint" )
        {
            // ["U1", dx, dy]
            FOOTPRINT* foot = m_board->FindFootprintByReference( wxString::FromUTF8( arg.at( 0 ).get<std::string>() ) );

            if( !foot )
                return fail( "no footprint " + arg.at( 0 ).get<std::string>() );

            foot->Move( fromMm( arg.at( 1 ).get<double>(), arg.at( 2 ).get<double>() ) );
            m_board->BuildConnectivity();
            r["fields_checked"] = checkFields();
        }
        else if( key == "flip_footprint" )
        {
            // ["R2"]: to the other side, about its own position (left-right)
            FOOTPRINT* foot = m_board->FindFootprintByReference( wxString::FromUTF8( arg.at( 0 ).get<std::string>() ) );

            if( !foot )
                return fail( "no footprint " + arg.at( 0 ).get<std::string>() );

            foot->Flip( foot->GetPosition(), FLIP_DIRECTION::LEFT_RIGHT );
            m_board->BuildConnectivity();
            r["fields_checked"] = checkFields();
        }
        else if( key == "rotate_footprint" )
        {
            FOOTPRINT* foot = m_board->FindFootprintByReference( wxString::FromUTF8( arg.at( 0 ).get<std::string>() ) );

            if( !foot )
                return fail( "no footprint " + arg.at( 0 ).get<std::string>() );

            foot->Rotate( foot->GetPosition(), EDA_ANGLE( arg.at( 1 ).get<double>(), DEGREES_T ) );
            m_board->BuildConnectivity();
            r["fields_checked"] = checkFields();
        }
        else if( key == "pad_net" )
        {
            // ["J1.3", "NET"]: as Update PCB would
            const std::string name = arg.at( 0 ).get<std::string>();
            const size_t      dot = name.find( '.' );
            FOOTPRINT*        foot = m_board->FindFootprintByReference( wxString::FromUTF8( name.substr( 0, dot ) ) );
            PAD*              pad = nullptr;

            for( PAD* p : foot ? foot->Pads() : std::deque<PAD*>() )
            {
                if( utf8( p->GetNumber() ) == name.substr( dot + 1 ) )
                    pad = p;
            }

            if( !pad )
                return fail( "no pad " + name );

            const wxString netName = wxString::FromUTF8( arg.at( 1 ).get<std::string>() );
            NETINFO_ITEM*  net = m_board->FindNet( netName );

            if( !net )
            {
                net = new NETINFO_ITEM( m_board.get(), netName );
                m_board->Add( net );
            }

            pad->SetNet( net );
            m_board->BuildConnectivity();
            r["fields_checked"] = checkFields();
        }
        else if( key == "keepout" )
        {
            // [x0, y0, x1, y1]: a rule area on every copper layer, no tracks, no vias
            ZONE* zone = new ZONE( m_board.get() );
            zone->SetIsRuleArea( true );
            zone->SetDoNotAllowTracks( true );
            zone->SetDoNotAllowVias( true );
            zone->SetDoNotAllowZoneFills( false );
            zone->SetLayerSet( LSET::AllCuMask() & m_board->GetEnabledLayers() );

            const VECTOR2I a = fromMm( arg.at( 0 ).get<double>(), arg.at( 1 ).get<double>() );
            const VECTOR2I b = fromMm( arg.at( 2 ).get<double>(), arg.at( 3 ).get<double>() );

            zone->AppendCorner( VECTOR2I( a.x, a.y ), -1 );
            zone->AppendCorner( VECTOR2I( b.x, a.y ), -1 );
            zone->AppendCorner( VECTOR2I( b.x, b.y ), -1 );
            zone->AppendCorner( VECTOR2I( a.x, b.y ), -1 );
            m_board->Add( zone );
        }
        else if( key == "zone" )
        {
            // {"net": "+3V3", "layer": "In2.Cu"}: a copper zone over the board, as a person
            // pours a plane
            NETINFO_ITEM*      net = m_board->FindNet( wxString::FromUTF8( arg.value( "net", std::string() ) ) );
            const PCB_LAYER_ID layer = m_board->GetLayerID( wxString::FromUTF8( arg.value( "layer", std::string() ) ) );
            const BOX2I        box = m_board->GetBoardEdgesBoundingBox();

            if( !net || layer == UNDEFINED_LAYER )
                return fail( "no such net or layer: " + arg.dump() );

            ZONE* zone = new ZONE( m_board.get() );
            zone->SetLayer( layer );
            zone->SetNet( net );
            zone->AppendCorner( box.GetOrigin(), -1 );
            zone->AppendCorner( VECTOR2I( box.GetRight(), box.GetTop() ), -1 );
            zone->AppendCorner( box.GetEnd(), -1 );
            zone->AppendCorner( VECTOR2I( box.GetLeft(), box.GetBottom() ), -1 );
            m_board->Add( zone );
            m_board->BuildConnectivity();
        }
        else if( key == "regenerate" )
        {
            if( !m_field )
                return fail( "no field to regenerate" );

            r["regenerated"] = replan( m_field );
        }
        else if( key == "reload" )
        {
            return reload( r );
        }
        else
        {
            throw MALFORMED( "unknown step " + key );
        }

        r["ok"] = true;
        return r;
    }

    // ---- Drag ----

    /**
     * A drag as the tool runs it: every move planned warm (fp::Planner::set_warm), the release
     * planned cold.  {"point": ["hub1", 0], "path": [[x,y], ...]} drags a handle through the
     * points (the last is where it is let go: on a part it snaps); {"shape": "stroke1",
     * "path": [[dx,dy], ...]} drags a whole shape by each step; {"blend": [mm, ...]} drags the
     * blend dial (the last is where it is let go).
     */
    json& drag( json& r, const json& aArg )
    {
        FIELD_EDITOR      editor( m_def );
        const json        path = aArg.value( "path", aArg.value( "blend", json::array() ) );
        int               shape = -1;
        int               index = 0;

        if( !path.is_array() || path.empty() )
            throw MALFORMED( "a drag has a path (or blend values)" );

        if( aArg.contains( "point" ) )
        {
            shape = m_def.Find( wxString::FromUTF8( aArg["point"].at( 0 ).get<std::string>() ) );
            index = aArg["point"].at( 1 ).get<int>();
        }
        else if( aArg.contains( "shape" ) )
        {
            shape = m_def.Find( wxString::FromUTF8( aArg["shape"].get<std::string>() ) );
        }
        else if( !aArg.contains( "blend" ) )
        {
            throw MALFORMED( "a drag names a point, a shape or the blend" );
        }

        if( ( aArg.contains( "point" ) || aArg.contains( "shape" ) ) && shape < 0 )
        {
            r["ok"] = false;
            r["why"] = "no such shape";
            return r;
        }

        // The board as the planner sees it, built once for the drag (as the tool keeps it)
        FIELD_DEF def = m_def;

        auto scene = std::make_shared<FIELD_SCENE>();

        if( !FieldBuildScene( m_board.get(), def,
                              m_field ? m_field->CopperIds() : std::set<KIID>(), *scene ) )
        {
            r["ok"] = false;
            r["why"] = utf8( scene->m_why );
            return r;
        }

        json steps = json::array();
        json release;
        std::vector<double> warmSecs;

        for( size_t k = 0; k < path.size(); k++ )
        {
            const bool last = k + 1 == path.size();

            if( aArg.contains( "blend" ) )
            {
                m_def.m_blend = path[k].get<double>();
            }
            else if( aArg.contains( "point" ) )
            {
                const VECTOR2I at = jsonMm( path[k] );
                editor.MovePoint( shape, index, at, last );
            }
            else
            {
                editor.MoveShape( shape, jsonMm( path[k] ) );
            }

            FIELD_SHAPES shapes;

            if( !FieldShapes( m_def, shapes, nullptr, m_board.get(), scene.get() ) )
                continue;

            // A move: warm; let go: cold
            std::shared_ptr<FIELD_RESULT> res = FIELD_WORKER::PlanNow( scene, shapes, m_planner,
                                                                       m_plannerKey, !last );
            json o = { { "ok", res->Ok() }, { "warm", res->m_warm },
                       { "reused", res->m_reused }, { "seconds", res->m_seconds } };

            if( res->Ok() )
            {
                const FIELD_METERS m = FieldMeters( res->m_plan, *scene, m_board.get(),
                                                    &res->m_shapes );
                o["connections"] = m.m_connections;
                o["needed"] = m.m_needed;
                o["left_out"] = (int) ( m.m_leftOut.size() + m.m_stuckPads.size() );
            }
            else
            {
                o["why"] = res->m_error;
            }

            if( last )
            {
                release = o;
            }
            else
            {
                warmSecs.push_back( res->m_seconds );
                steps.push_back( o );
            }
        }

        std::sort( warmSecs.begin(), warmSecs.end() );

        r["steps"] = steps;
        r["release"] = release;
        r["warm_median_s"] = warmSecs.empty() ? 0.0 : warmSecs[warmSecs.size() / 2];
        r["ok"] = release.value( "ok", false );
        return r;
    }

    // ---- Route ----

    json& route( json& r )
    {
        // The tool's Route (route_field_run.h): the scene, a cold plan, the self-check, the copper
        FIELD_ROUTE_OPTIONS options;
        options.m_planJson = true;

        FIELD_ROUTED routed = FieldRoute( m_board.get(), m_def, m_field, m_planner, m_plannerKey,
                                          options );

        if( !routed.m_ok )
        {
            r["ok"] = false;
            r["why"] = routed.m_why;
            return r;
        }

        r.update( routed.m_report );

        // The plan as the core writes it, to compare with the core's own runs
        std::ofstream( m_outDir / ( "plan_" + std::to_string( ++m_routes ) + ".json" ) )
                << routed.m_planJson << "\n";

        m_field = routed.m_field;
        m_def = m_field->Def();
        return r;
    }

    /// Plan aField again as the generator tool does; the outcome.
    json replan( PCB_ROUTE_FIELD* aField )
    {
        json                     o;
        const std::string        before = PCB_ROUTE_FIELD::CopperDigest( aField->Copper() );
        const std::string        signature = aField->Signature( m_board.get() );
        std::vector<BOARD_ITEM*> made;
        wxString                 why;
        auto                     t0 = std::chrono::steady_clock::now();

        if( aField->Replan( m_board.get(), made, why ) )
        {
            FieldReplaceCopper( m_board.get(), aField, made );
            m_def = aField->Def();
            o["rebuilt"] = true;
        }
        else
        {
            aField->SetAttention( why );
            aField->SetTried( signature );
            o["rebuilt"] = false;
            o["why"] = utf8( why );
        }

        o["seconds"] = std::chrono::duration<double>( std::chrono::steady_clock::now() - t0 ).count();
        o["changed"] = PCB_ROUTE_FIELD::CopperDigest( aField->Copper() ) != before;
        o["connections"] = aField->Connections();
        o["needed"] = aField->Needed();
        o["left_out"] = aField->LeftOut();
        char digest[24];
        snprintf( digest, sizeof digest, "%016zx",
                  std::hash<std::string>()( PCB_ROUTE_FIELD::CopperDigest( aField->Copper() ) ) );
        o["digest"] = digest;
        return o;
    }

    /// As GENERATOR_TOOL::CheckBraids after a change: fields whose parts or nets changed.
    json checkFields()
    {
        json out = json::array();

        for( PCB_GENERATOR* gen : m_board->Generators() )
        {
            PCB_ROUTE_FIELD* field = dynamic_cast<PCB_ROUTE_FIELD*>( gen );

            if( field && field->NeedsReplan( m_board.get() ) )
                out.push_back( replan( field ) );
        }

        return out;
    }

    // ---- DRC ----

    void refill( json& r )
    {
        r["refilled_zones"] = FieldRefillZones( m_board.get() );
    }

    /// KiCad's DRC, unconnected items counted by the class of their net as the field took it.
    void drc( json& r )
    {
        r.update( FieldDrcJson( m_board.get(), m_def, m_field ) );
    }

    // ---- Saving ----

    json& reload( json& r )
    {
        const fs::path path = m_outDir / "reload.kicad_pcb";
        PCB_IO_KICAD_SEXPR io;

        io.SaveBoard( wxString::FromUTF8( path.string() ), *m_board );

        std::unique_ptr<BOARD> again = KI_TEST::ReadBoardFromFileOrStream( path.string() );
        PCB_ROUTE_FIELD*       field = nullptr;

        for( PCB_GENERATOR* gen : again ? again->Generators() : std::deque<PCB_GENERATOR*>() )
            field = field ? field : dynamic_cast<PCB_ROUTE_FIELD*>( gen );

        r["field"] = field != nullptr;

        // The planes as zones: each copper zone's net and layer
        json zones = json::array();

        for( const ZONE* z : again ? again->Zones() : ZONES() )
        {
            if( !z->GetIsRuleArea() )
                zones.push_back( utf8( z->GetNetname() ) + "@" + utf8( again->GetLayerName( z->GetLayer() ) ) );
        }

        r["zones"] = zones;

        if( field && m_field )
        {
            r["same_description"] = field->ToJson() == m_field->ToJson();
            r["same_copper"] = PCB_ROUTE_FIELD::CopperDigest( field->Copper() )
                               == PCB_ROUTE_FIELD::CopperDigest( m_field->Copper() );
            r["members"] = (int) field->GetItems().size();
            r["needs_replan"] = field->NeedsReplan( again.get() );
        }

        r["ok"] = field != nullptr;
        return r;
    }

    void saveBoard( const fs::path& aPath )
    {
        fs::create_directories( aPath.parent_path() );

        PCB_IO_KICAD_SEXPR io;
        io.SaveBoard( wxString::FromUTF8( aPath.string() ), *m_board );
        m_outBoard = aPath;

        for( const char* ext : { ".kicad_pro", ".kicad_dru" } )
        {
            fs::path from = m_boardPath;
            fs::path to = aPath;

            from.replace_extension( ext );
            to.replace_extension( ext );

            if( fs::exists( from ) && from != to )
                fs::copy_file( from, to, fs::copy_options::overwrite_existing );
        }
    }

    json fieldStatus()
    {
        if( !m_field )
            return json();

        return { { "name", utf8( m_field->GetName() ) },
                 { "status", m_field->NeedsAttention() ? "attention" : "ok" },
                 { "attention", utf8( m_field->Attention() ) },
                 { "connections", m_field->Connections() },
                 { "needed", m_field->Needed() },
                 { "left_out", m_field->LeftOut() },
                 { "items", (int) m_field->GetItems().size() },
                 { "description", json::parse( m_field->Def().ToJson() ) } };
    }

    json                         m_job;
    fs::path                     m_base;
    fs::path                     m_outDir;
    fs::path                     m_outBoard;
    fs::path                     m_boardPath;
    json                         m_status = json::object();
    SETTINGS_MANAGER             m_settingsManager;
    std::unique_ptr<BOARD>       m_board;
    FIELD_DEF                    m_def;
    PCB_ROUTE_FIELD*             m_field = nullptr;
    std::unique_ptr<fp::Planner> m_planner;
    std::string                  m_plannerKey;
    int                          m_routes = 0;
};


fs::path dataDir()
{
    return fs::path( KI_TEST::GetPcbnewTestDataDir() ) / "field_test";
}


/// The tests' out folders: under FIELD_TEST_OUT, else the working folder's field_drive_out.
fs::path tempOut( const std::string& aName )
{
    const char* env = std::getenv( "FIELD_TEST_OUT" );
    fs::path    out = ( env ? fs::path( env ) : fs::current_path() / "field_drive_out" ) / aName;
    fs::remove_all( out );
    return out;
}

} // namespace


/// The tests' plans stay out of the person's live trace (field_worker.cpp).
struct FIELD_NO_TRACE
{
    FIELD_NO_TRACE() { setenv( "KICAD_FIELD_NO_TRACE", "1", 1 ); }
};

BOOST_FIXTURE_TEST_SUITE( FieldDrive, FIELD_NO_TRACE )


/// FIELD_JOB names a job: run it (nothing without one).
BOOST_AUTO_TEST_CASE( Job )
{
    const char* job = std::getenv( "FIELD_JOB" );

    if( !job )
        return;

    FIELD_DRIVE drive;
    BOOST_REQUIRE( drive.Run( job ) );
}


/**
 * The checked-in example: a hub on U1 routes the small board completely, DRC clean with the
 * zones refilled; the field survives a save and load; moving U1 plans again (the hub stays
 * where it was put: shapes do not belong to parts).
 */
BOOST_AUTO_TEST_CASE( Example )
{
    FIELD_DRIVE drive;
    BOOST_REQUIRE( drive.Run( dataDir() / "drive_example.json", tempOut( "example" ) ) );

    const json routed = drive.Step( 1 );
    const json drc = drive.Step( 2 );

    BOOST_CHECK( routed["ok"].get<bool>() );
    BOOST_CHECK_EQUAL( routed["layers"]["ground"].get<std::string>(), "In1.Cu" );
    BOOST_CHECK_EQUAL( routed["layers"]["lane"].get<std::string>(), "In2.Cu" );
    BOOST_CHECK_EQUAL( routed["layers"]["hop"].get<std::string>(), "B.Cu" );
    BOOST_CHECK_EQUAL( routed["ground"].get<std::string>(), "GND" );
    BOOST_CHECK_EQUAL( routed["rails"].size(), 1 );
    BOOST_CHECK_EQUAL( routed["connections"].get<int>(), routed["needed"].get<int>() );
    BOOST_CHECK( routed["left_out"].empty() );
    BOOST_CHECK_EQUAL( drc["errors"].get<int>(), 0 );
    BOOST_CHECK_EQUAL( drc["signal_connected"].get<int>(), drc["signal_of"].get<int>() );
    BOOST_CHECK_EQUAL( drc["rail_connected"].get<int>(), drc["rail_of"].get<int>() );
    BOOST_CHECK_EQUAL( drc["unconnected"].value( "ground", 0 ), 0 );

    const json reload = drive.Step( 3 );

    BOOST_CHECK( reload["field"].get<bool>() );
    BOOST_CHECK( reload["same_description"].get<bool>() );
    BOOST_CHECK( reload["same_copper"].get<bool>() );
    BOOST_CHECK( !reload["needs_replan"].get<bool>() );

    // U1 moved: the field plans again, still complete
    const json moved = drive.Step( 4 );

    BOOST_REQUIRE_EQUAL( moved["fields_checked"].size(), 1 );
    BOOST_CHECK( moved["fields_checked"][0]["rebuilt"].get<bool>() );
    BOOST_CHECK( moved["fields_checked"][0]["changed"].get<bool>() );

    const json drc2 = drive.Step( 5 );
    BOOST_CHECK_EQUAL( drc2["errors"].get<int>(), 0 );

    const FIELD_SHAPE& hub = drive.Field()->Def().m_shapes.front();
    FOOTPRINT*         u1 = drive.Board()->FindFootprintByReference( wxS( "U1" ) );

    BOOST_REQUIRE( u1 );
    BOOST_CHECK( hub.m_points.front() == u1->GetPosition() - fromMm( 2, 1 ) );
}


/// A stroke from J1 to R1..R4: it routes completely.
BOOST_AUTO_TEST_CASE( Stroke )
{
    FIELD_DRIVE drive;
    BOOST_REQUIRE( drive.Run( dataDir() / "drive_stroke.json", tempOut( "stroke" ) ) );

    const json drawn = drive.Step( 0 );
    const json routed = drive.Step( 1 );
    const json drc = drive.Step( 2 );

    BOOST_CHECK_EQUAL( drawn["tail_of"].get<std::string>(), "" );
    BOOST_CHECK( routed["ok"].get<bool>() );
    BOOST_CHECK_EQUAL( routed["connections"].get<int>(), routed["needed"].get<int>() );
    BOOST_CHECK_EQUAL( drc["errors"].get<int>(), 0 );
}


/**
 * Plans again that would be worse keep the old copper: a keepout dropped over U1's pads, then
 * Regenerate: the copper is untouched and the field needs attention, saying why; a pad's net
 * changed (as Update PCB) plans again.
 */
BOOST_AUTO_TEST_CASE( Attention )
{
    FIELD_DRIVE drive;
    BOOST_REQUIRE( drive.Run( dataDir() / "drive_attention.json", tempOut( "attention" ) ) );

    const json netChanged = drive.Step( 2 );

    BOOST_REQUIRE_EQUAL( netChanged["fields_checked"].size(), 1 );
    BOOST_CHECK( netChanged["fields_checked"][0]["rebuilt"].get<bool>() );

    const json regen = drive.Step( 4 );

    BOOST_CHECK( !regen["regenerated"]["rebuilt"].get<bool>() );
    BOOST_CHECK( !regen["regenerated"]["changed"].get<bool>() );
    BOOST_CHECK( regen["regenerated"]["why"].get<std::string>().find( "worse" )
                 != std::string::npos );
    BOOST_CHECK( drive.Field()->NeedsAttention() );
}


/**
 * In the file a field is a plain group with its description in a custom property: KiCad
 * without Route Field reads its copper as a group, and keeps the property.
 */
BOOST_AUTO_TEST_CASE( StockKiCadReadsIt )
{
    FIELD_DRIVE drive;
    BOOST_REQUIRE( drive.Run( dataDir() / "drive_example.json", tempOut( "stock" ) ) );
    BOOST_REQUIRE( drive.Field() );

    std::ifstream in( drive.OutBoard() );
    std::string   text( ( std::istreambuf_iterator<char>( in ) ), std::istreambuf_iterator<char>() );

    BOOST_CHECK( text.find( "(generated" ) == std::string::npos );
    BOOST_CHECK( text.find( "(custom_property \"kicad_route_field\"" ) != std::string::npos );

    const std::string tag = "(custom_property \"kicad_route_field\"";
    std::string       stock = text;
    const fs::path    stockPath = drive.OutDir() / "as_stock.kicad_pcb";

    stock.replace( stock.find( tag ), tag.size(), "(custom_property \"kicad_route_field_unknown\"" );
    std::ofstream( stockPath ) << stock;

    std::unique_ptr<BOARD> plain = KI_TEST::ReadBoardFromFileOrStream( stockPath.string() );
    BOOST_REQUIRE( plain );
    BOOST_CHECK( plain->Generators().empty() );
    BOOST_REQUIRE_EQUAL( plain->Groups().size(), 1 );

    PCB_GROUP* group = plain->Groups().front();
    BOOST_CHECK_EQUAL( group->GetItems().size(), drive.Field()->GetItems().size() );
    BOOST_CHECK( group->GetCustomProperties().count( wxT( "kicad_route_field_unknown" ) ) == 1 );
}


/// The tool's gestures on a description: hubs, pens, drags, deletes; and the JSON round trip.
BOOST_AUTO_TEST_CASE( EditorGestures )
{
    FIELD_DEF    def;
    FIELD_EDITOR ed( def );

    ed.SetReach( pcbIUScale.mmToIU( 0.5 ) );

    // Each hub is another one
    ed.DropHub( fromMm( 10, 10 ) );
    ed.DropHub( fromMm( 30, 10 ) );
    BOOST_REQUIRE_EQUAL( def.m_shapes.size(), 2 );
    BOOST_CHECK( def.m_shapes[0].m_kind == FIELD_SHAPE::KIND::HUB );
    BOOST_CHECK( def.m_shapes[0].m_id != def.m_shapes[1].m_id );
    BOOST_CHECK_EQUAL( ed.Selected(), 1 );

    // And each stroke
    ed.PenClick( fromMm( 0, 0 ) );
    ed.PenClick( fromMm( 0, 0 ) );   // a double-click's first half: nothing
    ed.PenClick( fromMm( 10, 0 ) );
    ed.PenClick( fromMm( 20, 5 ) );
    BOOST_CHECK( ed.Drawing() );
    BOOST_CHECK( ed.PenFinish() );
    BOOST_REQUIRE_EQUAL( def.m_shapes.size(), 3 );
    BOOST_CHECK_EQUAL( def.m_shapes[2].m_points.size(), 3 );
    BOOST_CHECK( !def.m_shapes[2].IsTail() );
    BOOST_CHECK( !def.m_shapes[2].m_roundStart && !def.m_shapes[2].m_roundEnd );

    auto hit = ed.HitHandle( fromMm( 10.1, 0.1 ), pcbIUScale.mmToIU( 0.5 ) );
    BOOST_REQUIRE( hit );
    BOOST_CHECK_EQUAL( hit->first, 2 );
    BOOST_CHECK_EQUAL( hit->second, 1 );

    // A click on the stroke's line finds it
    BOOST_CHECK_EQUAL( ed.HitShape( fromMm( 5, 0.2 ), pcbIUScale.mmToIU( 0.5 ) ), 2 );

    ed.MovePoint( 2, 1, fromMm( 10, 3 ) );
    BOOST_CHECK( def.m_shapes[2].m_points[1] == fromMm( 10, 3 ) );

    // Round ends: a stroke's toggle, not a hub's
    BOOST_CHECK( ed.ToggleRound( 2, 0 ) );
    BOOST_CHECK( def.m_shapes[2].m_roundStart && !def.m_shapes[2].m_roundEnd );
    BOOST_CHECK( ed.ToggleRound( 2 ) );
    BOOST_CHECK( def.m_shapes[2].m_roundStart && def.m_shapes[2].m_roundEnd );
    BOOST_CHECK( !ed.ToggleRound( 0 ) );

    // A tail: a stroke started on a hub's handle; dragging the hub takes it along
    ed.PenClick( fromMm( 10.2, 10.1 ) );
    ed.PenClick( fromMm( 10, 25 ) );
    BOOST_CHECK( ed.PenFinish() );
    BOOST_REQUIRE_EQUAL( def.m_shapes.size(), 4 );
    BOOST_CHECK( def.m_shapes[3].IsTail() );
    BOOST_CHECK( def.m_shapes[3].m_from == def.m_shapes[0].m_id );
    BOOST_CHECK( def.m_shapes[3].m_points.front() == fromMm( 10, 10 ) );
    BOOST_CHECK( !def.m_shapes[3].IsBand() );         // no nets named: no band

    // A band: its nets by name, each once; a free stroke has none
    BOOST_CHECK( !ed.SetBand( 2, { wxS( "A" ) } ) );
    BOOST_CHECK( ed.SetBand( 3, { wxS( "A" ), wxS( "B" ), wxS( "A" ) } ) );
    BOOST_CHECK( def.m_shapes[3].IsBand() );
    BOOST_CHECK( def.m_shapes[3].m_bandNets == std::vector<wxString>( { wxS( "A" ), wxS( "B" ) } ) );

    // J on a pad: its net on, then off
    BOOST_CHECK( ed.ToggleBandNet( 3, wxS( "C" ) ) );
    BOOST_CHECK( ed.ToggleBandNet( 3, wxS( "A" ) ) );
    BOOST_CHECK( def.m_shapes[3].m_bandNets == std::vector<wxString>( { wxS( "B" ), wxS( "C" ) } ) );

    // Shift+J on a pad: a band net peels; not a net off the band
    BOOST_CHECK( ed.TogglePeelNet( 3, wxS( "C" ) ) );
    BOOST_CHECK( def.m_shapes[3].IsPeeled( wxS( "C" ) ) );
    BOOST_CHECK( !ed.TogglePeelNet( 3, wxS( "Z" ) ) );
    BOOST_CHECK( !ed.TogglePeelNet( 2, wxS( "C" ) ) );

    ed.MovePoint( 0, 0, fromMm( 12, 11 ), false );
    BOOST_CHECK( def.m_shapes[3].m_points.front() == fromMm( 12, 11 ) );

    // A stroke whose last end is dropped on a hub becomes its tail, turned round
    ed.PenClick( fromMm( 40, 30 ) );
    ed.PenClick( fromMm( 30.1, 10.2 ) );
    BOOST_CHECK( ed.PenFinish() );
    BOOST_REQUIRE_EQUAL( def.m_shapes.size(), 5 );
    BOOST_CHECK( def.m_shapes[4].m_from == def.m_shapes[1].m_id );
    BOOST_CHECK( def.m_shapes[4].m_points.front() == fromMm( 30, 10 ) );
    BOOST_CHECK( def.m_shapes[4].m_points.back() == fromMm( 40, 30 ) );

    def.m_settings.m_railWidths[wxS( "+5V" )] = 0.5;
    def.m_settings.m_markedNets = wxS( "USB_*" );
    def.m_blend = 3.5;
    def.m_shapes[0].m_inner = 7.5;

    FIELD_DEF again;
    BOOST_REQUIRE( again.FromJson( def.ToJson() ) );
    BOOST_CHECK_EQUAL( again.ToJson(), def.ToJson() );
    BOOST_CHECK( again == def );

    // In the JSON a band is a plain list of names, a peel its nets; no part anywhere
    const std::string text = def.ToJson();
    BOOST_CHECK( text.find( R"("band":["B","C"])" ) != std::string::npos );
    BOOST_CHECK( text.find( R"("peels":[{"approach":0.6,"nets":["C"]}])" ) != std::string::npos );
    BOOST_CHECK( text.find( "snaps" ) == std::string::npos );
    BOOST_CHECK( text.find( "\"fp\"" ) == std::string::npos );

    // J with nothing selected on a band: no band, no peels
    BOOST_CHECK( ed.SetBand( 3, {} ) );
    BOOST_CHECK( !def.m_shapes[3].IsBand() );
    BOOST_CHECK( def.m_shapes[3].m_peels.empty() );

    // Deleting a hub sets its tails free
    ed.DeleteShape( 0 );
    BOOST_REQUIRE_EQUAL( def.m_shapes.size(), 4 );
    BOOST_CHECK( !def.m_shapes[2].IsTail() );

    // Points: a stroke left with one point goes
    ed.DeletePoint( 1, 1 );
    BOOST_CHECK_EQUAL( def.m_shapes[1].m_points.size(), 2 );
    ed.DeletePoint( 1, 1 );
    BOOST_CHECK_EQUAL( def.m_shapes.size(), 3 );

    // A stroke of one click is dropped
    ed.PenClick( fromMm( 0, 0 ) );
    BOOST_CHECK( !ed.PenFinish() );
    BOOST_CHECK_EQUAL( def.m_shapes.size(), 3 );

    ed.Clear();
    BOOST_CHECK( def.m_shapes.empty() );
}


/// A field saved by the first version (one shape, no ids) loads as a field of that shape.
BOOST_AUTO_TEST_CASE( LoadsVersionOne )
{
    const std::string v1 = R"({"version":1,"shapes":[{"kind":"hub","points":[[20000000,15000000]],)"
                           R"("snaps":[{"index":0,"fp":"00000000-0000-0000-0000-000000000001",)"
                           R"("ref":"U1","offset":[0,0]}]}],"blend":0,"layers":{"front":"",)"
                           R"("ground":"","lane":"","hop":""},"settings":{"pitch":0,"track":0,)"
                           R"("clearance":0,"via":0,"drill":0,"min_radius":0.5,"hub_radius":10,)"
                           R"("bend_radius":0,"marked_nets":"","marked_classes":"",)"
                           R"("rail_widths":{},"rounds":4}})";
    FIELD_DEF def;

    BOOST_REQUIRE( def.FromJson( v1 ) );
    BOOST_REQUIRE_EQUAL( def.m_shapes.size(), 1 );
    BOOST_CHECK( def.m_shapes[0].IsHub() );
    BOOST_CHECK( !def.m_shapes[0].m_id.IsEmpty() );
    BOOST_CHECK( def.m_shapes[0].m_inner < 0 );
    BOOST_CHECK( def.HasOldParts() );   // its snap, converted when there is a board

    // A lone hub plans as the chart it always did
    FIELD_SHAPES shapes;
    BOOST_REQUIRE( FieldShapes( def, shapes ) );
    BOOST_CHECK( !shapes.m_field );
    BOOST_CHECK_EQUAL( shapes.m_chart.type, "hub" );
}


/**
 * The worker plans off the calling thread: requests sent in a burst (a drag) leave the newest
 * one planned; a second plan on the same board reuses the board's preparation.
 */
BOOST_AUTO_TEST_CASE( WorkerLatestWins )
{
    std::unique_ptr<BOARD> board = KI_TEST::ReadBoardFromFileOrStream(
            ( dataDir() / "field_test.kicad_pcb" ).string() );
    BOOST_REQUIRE( board );
    board->BuildConnectivity();

    FIELD_DEF    def;
    FIELD_EDITOR ed( def );
    ed.DropHub( fromMm( 20, 15 ) );

    auto scene = std::make_shared<FIELD_SCENE>();
    BOOST_REQUIRE( FieldBuildScene( board.get(), def, {}, *scene ) );

    FIELD_WORKER worker;
    int          heard = 0;
    worker.SetDone( [&]( std::shared_ptr<FIELD_RESULT> ) { heard++; } );

    uint64_t last = 0;

    for( int k = 0; k < 5; k++ )
    {
        FIELD_SHAPES shapes = scene->m_shapes;
        shapes.m_chart.at = shapes.m_chart.at + fp::V( 0.2 * k, 0.1 * k );
        last = worker.Submit( scene, shapes );
    }

    std::shared_ptr<FIELD_RESULT> result = worker.Wait( last );

    BOOST_REQUIRE( result );
    BOOST_CHECK_EQUAL( result->m_id, last );
    BOOST_CHECK( result->Ok() );
    BOOST_CHECK( !worker.Busy() );
    BOOST_CHECK( heard >= 1 && heard <= 5 );

    // The same board, the hub moved: the preparation is reused
    FIELD_SHAPES shapes = scene->m_shapes;
    shapes.m_chart.at = shapes.m_chart.at + fp::V( 1, 0 );
    result = worker.Wait( worker.Submit( scene, shapes ) );

    BOOST_REQUIRE( result );
    BOOST_CHECK( result->m_reused );
}


/// The overlay's families: lanes and hops of a hub and of a stroke, inside the board's box.
BOOST_AUTO_TEST_CASE( OverlayFamilies )
{
    const BOX2I board( fromMm( 0, 0 ), fromMm( 40, 30 ) );

    for( const char* kind : { "hub", "stroke" } )
    {
        FIELD_DEF    def;
        FIELD_EDITOR ed( def );

        if( std::string( kind ) == "hub" )
        {
            ed.DropHub( fromMm( 20, 15 ) );
        }
        else
        {
            ed.PenClick( fromMm( 2, 25 ) );
            ed.PenClick( fromMm( 20, 10 ) );
            ed.PenClick( fromMm( 38, 20 ) );
            BOOST_REQUIRE( ed.PenFinish() );
        }

        fp::ChartSpec chart;
        BOOST_REQUIRE( FieldChart( def, chart ) );

        const FIELD_FAMILIES f = FieldFamilies( chart, board, 0.34, 40 );

        BOOST_TEST_CONTEXT( kind )
        {
            BOOST_CHECK( f.m_lanes.size() >= 10 );
            BOOST_CHECK( f.m_hops.size() >= 10 );
            BOOST_CHECK( f.m_step >= 0.34 );

            const BOX2D clip( VECTOR2D( board.GetOrigin() ), VECTOR2D( board.GetSize() ) );

            for( const auto& line : f.m_lanes )
            {
                for( const VECTOR2D& p : line )
                    BOOST_CHECK( clip.Contains( p ) );
            }

            if( std::string( kind ) == "stroke" )
                BOOST_CHECK( f.m_shape.size() >= 2 );
        }
    }
}


/// The step aIndex of a drive whose step is aKey (the first such from aIndex on).
static json stepOf( const FIELD_DRIVE& aDrive, const std::string& aKey, size_t aFrom = 0 )
{
    const json& steps = aDrive.Status()["steps"];

    for( size_t k = aFrom; k < steps.size(); k++ )
    {
        if( steps[k]["step"].contains( aKey ) )
            return steps[k]["result"];
    }

    return json();
}


/// KiCad's own count of the signal connections made matches the plan's (none lost on the way
/// to the board), and DRC finds no error.
static void checkOnBoard( const json& aRoute, const json& aDrc )
{
    BOOST_CHECK_EQUAL( aDrc["errors"].get<int>(), 0 );
    BOOST_CHECK_EQUAL( aDrc["signal_connected"].get<int>(),
                       aRoute["signal_of"].get<int>() - aRoute["signal_missing"].get<int>() );
    BOOST_CHECK_EQUAL( aDrc["rail_connected"].get<int>(),
                       aDrc["rail_of"].get<int>() - aRoute["rail_missing"].get<int>() );

    // Every ground pad reaches the plane, as KiCad counts it
    BOOST_CHECK_EQUAL( aDrc["unconnected"].value( "ground", 0 ), 0 );

    // And every power plane pad reaches its plane (the power stack)
    BOOST_CHECK_EQUAL( aDrc["unconnected"].value( "plane", 0 ), 0 );

    // The self-check before commit found nothing the core had not (it runs the same inside)
    BOOST_CHECK_EQUAL( aRoute["self_check_unjoined"].get<int>(), 0 );
}


/**
 * Several shapes in one field: hubs on U1 and C1 and a stroke with round ends, blended; it
 * plans through set_field, routes completely, DRC clean; the field is saved and loaded the
 * same; an end turned open plans again.
 */
BOOST_AUTO_TEST_CASE( Shapes )
{
    FIELD_DRIVE drive;
    BOOST_REQUIRE( drive.Run( dataDir() / "drive_shapes.json", tempOut( "shapes" ) ) );

    const json routed = drive.Step( 4 );

    BOOST_REQUIRE( routed["ok"].get<bool>() );
    BOOST_CHECK( routed["field"].get<bool>() );
    BOOST_CHECK_EQUAL( routed["shapes"].get<int>(), 3 );
    BOOST_CHECK_EQUAL( routed["blend"].get<double>(), 3.0 );
    BOOST_CHECK_EQUAL( routed["connections"].get<int>(), routed["needed"].get<int>() );
    BOOST_CHECK( routed["problem_kinds"].contains( "saddle" ) );
    checkOnBoard( routed, drive.Step( 5 ) );

    const json reload = drive.Step( 6 );

    BOOST_CHECK( reload["same_description"].get<bool>() );
    BOOST_CHECK( reload["same_copper"].get<bool>() );
    BOOST_CHECK( !reload["needs_replan"].get<bool>() );

    const FIELD_DEF& def = drive.Field()->Def();

    BOOST_REQUIRE_EQUAL( def.m_shapes.size(), 3 );
    BOOST_CHECK( !def.m_shapes[2].m_roundStart && def.m_shapes[2].m_roundEnd );

    const json again = drive.Step( 8 );

    BOOST_REQUIRE( again["ok"].get<bool>() );
    BOOST_CHECK( again["planner_reused"].get<bool>() );   // the board's preparation kept
    checkOnBoard( again, drive.Step( 9 ) );
}


/**
 * A tail pulled out of U1's hub and ended by J1, its band the nets named (S1..S8, U1 to J1):
 * the band ends on J1 (found from those nets' pads), in order; its order crossings are named
 * net by net; DRC clean, what is planned is on the board, saved and loaded the same.  The band
 * taken away (J with nothing selected), the field routes completely.
 */
BOOST_AUTO_TEST_CASE( Band )
{
    FIELD_DRIVE drive;
    BOOST_REQUIRE( drive.Run( dataDir() / "drive_band.json", tempOut( "band" ) ) );

    const json drawn = drive.Step( 1 );

    BOOST_CHECK_EQUAL( drawn["tail_of"].get<std::string>(), "hub1" );
    BOOST_CHECK( drawn["band"].get<bool>() );
    BOOST_CHECK_EQUAL( drawn["band_nets"].size(), 8 );

    const json routed = drive.Step( 2 );

    BOOST_REQUIRE( routed["ok"].get<bool>() );
    BOOST_REQUIRE_EQUAL( routed["bands"].size(), 1 );

    const json band = routed["bands"][0];

    BOOST_CHECK_EQUAL( band["lanes"].get<int>(), 8 );     // S1..S8
    BOOST_CHECK_EQUAL( band["to"].get<std::string>(), "J1" );
    BOOST_CHECK_EQUAL( band["from"].get<std::string>(), "hub1" );

    // The crossings at the hub, as many as the core counts (a spoke under another band net's
    // ring), each naming its two nets and where it is
    int crossings = 0;

    for( const json& p : routed["problems"] )
    {
        if( p["kind"].get<std::string>() == "band crossing at the hub" )
        {
            crossings++;
            BOOST_CHECK( p["what"].get<std::string>().find( " over " ) != std::string::npos );
            BOOST_CHECK( p.contains( "box" ) );
        }
    }

    BOOST_CHECK_EQUAL( crossings, band["hub_order_crossings"].get<int>() );
    BOOST_CHECK_EQUAL( crossings, (int) band["crossings"].size() );
    checkOnBoard( routed, drive.Step( 3 ) );

    const json reload = drive.Step( 4 );

    BOOST_CHECK( reload["same_description"].get<bool>() );
    BOOST_CHECK( reload["same_copper"].get<bool>() );

    const json plain = drive.Step( 6 );

    BOOST_REQUIRE( plain["ok"].get<bool>() );
    BOOST_CHECK( plain["bands"].empty() );
    BOOST_CHECK_EQUAL( plain["connections"].get<int>(), plain["needed"].get<int>() );
    checkOnBoard( plain, drive.Step( 7 ) );
}


/**
 * The overlay's families of a field, from the grid contract: lanes and hops of two hubs and a
 * banded tail, the band's lanes (one per net), the saddle between the hubs, the stroke's curve.
 */
BOOST_AUTO_TEST_CASE( FieldOverlayFamilies )
{
    std::unique_ptr<BOARD> board = KI_TEST::ReadBoardFromFileOrStream(
            ( dataDir() / "field_test.kicad_pcb" ).string() );
    BOOST_REQUIRE( board );
    board->BuildConnectivity();

    FIELD_DEF    def;
    FIELD_EDITOR ed( def );

    ed.DropHub( board->FindFootprintByReference( wxS( "U1" ) )->GetPosition() );
    ed.DropHub( board->FindFootprintByReference( wxS( "C1" ) )->GetPosition() );
    ed.PenClick( fromMm( 20, 15 ) );
    ed.PenClick( fromMm( 5, 15 ) );
    BOOST_REQUIRE( ed.PenFinish() );
    BOOST_REQUIRE( ed.SetBand( 2, { wxS( "S1" ), wxS( "S2" ), wxS( "S3" ), wxS( "S4" ),
                                    wxS( "S5" ), wxS( "S6" ), wxS( "S7" ), wxS( "S8" ) } ) );
    def.m_blend = 2;

    // A short tail: the fan and the peel kept small, so the funnel fits on its first straight
    def.m_shapes[2].m_fan = 4;
    def.m_shapes[2].m_peel = 1;

    auto scene = std::make_shared<FIELD_SCENE>();
    BOOST_REQUIRE( FieldBuildScene( board.get(), def, {}, *scene ) );
    BOOST_REQUIRE( scene->m_shapes.m_field );

    const FIELD_FAMILIES f = FieldFamilies( scene->m_shapes, board->GetBoardEdgesBoundingBox(),
                                            scene->m_scene.rules, &scene->m_scene.pads );

    BOOST_CHECK( f.m_why.IsEmpty() );
    BOOST_CHECK( f.m_lanes.size() >= 10 );
    BOOST_CHECK( f.m_hops.size() >= 10 );
    BOOST_CHECK_EQUAL( f.m_curves.size(), 1 );
    BOOST_CHECK_EQUAL( f.m_bandLanes.size(), 8 );
    BOOST_CHECK( f.m_saddles.size() >= 1 );
    BOOST_REQUIRE_EQUAL( f.m_bands.size(), 1 );
    BOOST_CHECK_EQUAL( f.m_bands[0].lanes, 8 );

    // The band's nets: those named
    const fp::ShapeSpec& tail = scene->m_shapes.m_spec.shapes[2];
    BOOST_CHECK_EQUAL( tail.band.nets.size(), 8 );

    for( const std::string& net : tail.band.nets )
        BOOST_CHECK( net.size() == 2 && net[0] == 'S' );
}


/**
 * A field planned again off the UI thread (FIELD_REPLANNER, as the generator tool does after a
 * part moved): the plan comes back for the board as it was asked for and is taken; a plan for
 * a board that moved on since is stale and not taken.
 */
BOOST_AUTO_TEST_CASE( ReplanOffThread )
{
    FIELD_DRIVE drive;
    BOOST_REQUIRE( drive.Run( dataDir() / "drive_shapes.json", tempOut( "replan" ) ) );

    BOARD*           board = drive.Board();
    PCB_ROUTE_FIELD* field = drive.Field();
    FOOTPRINT*       u1 = board->FindFootprintByReference( wxS( "U1" ) );

    BOOST_REQUIRE( field && u1 );

    const std::string before = PCB_ROUTE_FIELD::CopperDigest( field->Copper() );
    FIELD_REPLANNER   replanner;
    int               heard = 0;

    replanner.SetDone( [&]( const KIID& ) { heard++; } );

    u1->Move( fromMm( 1, 0 ) );
    board->BuildConnectivity();
    BOOST_REQUIRE( field->NeedsReplan( board ) );

    wxString why;
    BOOST_REQUIRE( replanner.Request( board, field, why ) );

    replanner.Wait( field->m_Uuid );

    std::vector<BOARD_ITEM*> made;
    bool                     stale = false;

    BOOST_REQUIRE( replanner.Take( board, field, made, why, stale ) );
    BOOST_CHECK( !stale );
    BOOST_CHECK( heard >= 1 );
    BOOST_CHECK( !made.empty() );
    BOOST_CHECK( PCB_ROUTE_FIELD::CopperDigest( made ) != before );
    BOOST_CHECK( !field->NeedsReplan( board ) );   // the field took the board as it is now

    for( BOARD_ITEM* item : made )
        delete item;

    // Asked, then the board moved on before the plan was taken: stale
    u1->Move( fromMm( 1, 0 ) );
    BOOST_REQUIRE( replanner.Request( board, field, why ) );
    replanner.Wait( field->m_Uuid );
    u1->Move( fromMm( 0, 1 ) );

    made.clear();
    BOOST_CHECK( !replanner.Take( board, field, made, why, stale ) );
    BOOST_CHECK( stale );
    BOOST_CHECK( made.empty() );
}


/// The settings a project keeps for its next field: taken from a field, given to a new one.
BOOST_AUTO_TEST_CASE( ProjectSettings )
{
    FIELD_PROJECT_SETTINGS kept( nullptr );
    FIELD_DEF              def;

    BOOST_CHECK( kept.Empty() );

    def.m_settings.m_pitch = 0.45;
    def.m_settings.m_markedNets = wxS( "USB_*" );
    def.m_blend = 4;

    BOOST_CHECK( kept.TakeFrom( def ) );
    BOOST_CHECK( !kept.TakeFrom( def ) );   // nothing new

    FIELD_DEF fresh;
    kept.ApplyTo( fresh );

    BOOST_CHECK( fresh.m_settings == def.m_settings );
    BOOST_CHECK_EQUAL( fresh.m_blend, 4.0 );
    BOOST_CHECK( fresh.m_shapes.empty() );
}


/// The playground's boards (braid-experiments/field-playground, or FIELD_PLAYGROUND).
static std::optional<fs::path> playground()
{
    const char* env = std::getenv( "FIELD_PLAYGROUND" );
    fs::path    dir = env ? fs::path( env )
                          : fs::path( wxGetHomeDir().ToStdString() )
                                    / "Desktop/shieldy/Dev-Embedded/braid-experiments/field-playground";

    if( !fs::exists( dir / "jobs" ) )
        return std::nullopt;

    return dir;
}


/**
 * The core's numbers on real boards (its SCENE.md), drawn through the tool's gestures and
 * planned through the KiCad scene: G474 two hubs blended (48/48 signal, 34/34 rail), G474 and
 * Dock Mini hub plus stroke (47/48, 33/34), G474 hub with a banded tail (48/48 signal, 34/34
 * rail since core a414eeb; it was 45/48 and 34/34 at d027616),
 * Keys Mini with a hub, an S tail, its band and gathers (32/32 since core ceb8eba; it was
 * 27/32).  Each DRC clean with the zones refilled, what is planned on the board as KiCad counts
 * it, saved and loaded the same.
 *
 * The playground's band jobs predate named band nets (their tail ended on a part and the band
 * took the nets between the parts): they are run with their bands' nets named, the nets that
 * rule gave (G474: U1's six to H1; Keys Mini: U1's eighteen to J4), from a copy of the job.
 */
BOOST_AUTO_TEST_CASE( Playground )
{
    std::optional<fs::path> dir = playground();

    if( !dir )
    {
        BOOST_TEST_MESSAGE( "no field playground: skipped" );
        return;
    }

    struct CASE
    {
        const char* job;
        int         signalAtLeast;
        int         railAtLeast;
    };

    const CASE cases[] = { { "g474_2hub_b6", 48, 34 },
                           { "g474_hubstroke", 47, 34 },
                           { "dock-mini_hubstroke", 33, 14 },
                           { "g474_band", 48, 34 },
                           { "keys-mini_band", 32, 9 } };

    const std::map<std::string, std::vector<std::string>> bandNets = {
        { "g474_band", { "SWDIO", "SWCLK", "SWO", "NRST", "VCP_RX", "VCP_TX" } },
        { "keys-mini_band", { "/BR4", "/SCAN0", "/MK4", "/SCAN1", "/BR5", "/SCAN2", "/MK5",
                              "/SCAN3", "/BR6", "/SCAN4", "/MK6", "/SCAN5", "/BR7", "/SCAN6",
                              "/MK7", "/SCAN7", "/BR8", "/MK8" } } };

    for( const CASE& c : cases )
    {
        BOOST_TEST_CONTEXT( c.job )
        {
            const fs::path jobs = *dir / "jobs";
            const fs::path out = tempOut( std::string( "pg_" ) + c.job );
            fs::path       job = jobs / ( std::string( c.job ) + ".json" );

            // A band job: a copy with its tail's nets named, its board where the job says
            if( auto named = bandNets.find( c.job ); named != bandNets.end() )
            {
                json j = loadJobText( job );

                j["board"] = resolve( j["board"].get<std::string>(), jobs ).string();
                j.erase( "out_dir" );

                for( json& step : j["steps"] )
                {
                    if( step.contains( "stroke" ) && step["stroke"].is_object() )
                        step["stroke"]["band"] = named->second;
                }

                fs::create_directories( out );
                job = out / "job.json";
                std::ofstream( job ) << j.dump( 1 ) << "\n";
            }

            FIELD_DRIVE drive;
            BOOST_REQUIRE( drive.Run( job, out ) );

            const json routed = stepOf( drive, "route" );
            const json drc = stepOf( drive, "drc" );
            const json reload = stepOf( drive, "reload" );

            BOOST_REQUIRE( routed["ok"].get<bool>() );
            BOOST_CHECK( routed["field"].get<bool>() );
            BOOST_CHECK_GE( routed["signal_of"].get<int>() - routed["signal_missing"].get<int>(),
                            c.signalAtLeast );
            BOOST_CHECK_GE( drc["rail_connected"].get<int>(), c.railAtLeast );
            checkOnBoard( routed, drc );
            BOOST_CHECK( reload["same_description"].get<bool>() );
            BOOST_CHECK( reload["same_copper"].get<bool>() );
            BOOST_CHECK( !reload["needs_replan"].get<bool>() );
        }
    }
}


/**
 * Mixed shapes with a stroke open at both ends (the core's field_test_open_stroke fixture):
 * hubs on U1 and C1 and a sided stroke, blended.  Its far-side lanes are no longer mirrored
 * (core 5162660): 12 of 12 signal and 3 of 3 rail joins, DRC clean, all of it connected as
 * KiCad counts it, saved and loaded the same.
 */
BOOST_AUTO_TEST_CASE( OpenStroke )
{
    FIELD_DRIVE drive;
    BOOST_REQUIRE( drive.Run( dataDir() / "drive_open_stroke.json", tempOut( "open_stroke" ) ) );

    const json routed = stepOf( drive, "route" );

    BOOST_REQUIRE( routed["ok"].get<bool>() );
    BOOST_CHECK( routed["field"].get<bool>() );
    BOOST_CHECK_EQUAL( routed["shapes"].get<int>(), 3 );
    BOOST_CHECK_EQUAL( routed["signal_of"].get<int>(), 12 );
    BOOST_CHECK_EQUAL( routed["signal_missing"].get<int>(), 0 );
    BOOST_CHECK_EQUAL( routed["rail_missing"].get<int>(), 0 );
    BOOST_CHECK_EQUAL( routed["connections"].get<int>(), routed["needed"].get<int>() );

    const FIELD_DEF& def = drive.Field()->Def();
    BOOST_REQUIRE_EQUAL( def.m_shapes.size(), 3 );
    BOOST_CHECK( !def.m_shapes[2].m_roundStart && !def.m_shapes[2].m_roundEnd );

    const json drc = stepOf( drive, "drc" );
    checkOnBoard( routed, drc );
    BOOST_CHECK( drc["unconnected_nets"].empty()
                 || drc["unconnected"].value( "signal", 0 ) == 0 );

    const json reload = stepOf( drive, "reload" );
    BOOST_CHECK( reload["same_description"].get<bool>() );
    BOOST_CHECK( reload["same_copper"].get<bool>() );
}


/**
 * The newer core's numbers in the pane: the share of the ground plane cut and its longest
 * slot, the joins at vias and how many are rounded (rounded joins are on by default), and
 * nothing the self-check before commit takes off.
 */
BOOST_AUTO_TEST_CASE( PlaneAndJoins )
{
    FIELD_DRIVE drive;
    BOOST_REQUIRE( drive.Run( dataDir() / "drive_shapes.json", tempOut( "plane_joins" ) ) );

    const json routed = stepOf( drive, "route" );

    BOOST_REQUIRE( routed["ok"].get<bool>() );
    BOOST_CHECK_GT( routed["plane"]["removed_pct"].get<double>(), 0.0 );
    BOOST_CHECK_LT( routed["plane"]["removed_pct"].get<double>(), 100.0 );
    BOOST_CHECK_GE( routed["plane"]["longest_slot_mm"].get<double>(), 0.0 );
    BOOST_CHECK_EQUAL( routed["plane"]["layer"].get<std::string>(), "In1.Cu" );
    BOOST_CHECK_GT( routed["joins"].get<int>(), 0 );
    BOOST_CHECK_GT( routed["joins_rounded"].get<int>(), 0 );
    BOOST_CHECK_LE( routed["joins_rounded"].get<int>(), routed["joins"].get<int>() );
    BOOST_CHECK_EQUAL( routed["copper_unjoined"].get<int>(), 0 );
    BOOST_CHECK_EQUAL( routed["self_check_unjoined"].get<int>(), 0 );

    // A plane slot, when the core reports one, comes with where it is
    for( const json& p : routed["problems"] )
    {
        if( p["kind"].get<std::string>() == "plane slot" || p["kind"].get<std::string>() == "left out" )
            BOOST_CHECK( p.contains( "box" ) );
    }
}


/**
 * The self-check refuses to count what the copper does not join: a plan with one signal net's
 * tracks taken away loses that net's connections (done goes down, the net is left out, the
 * meters say so), while the plan as planned loses nothing.
 */
BOOST_AUTO_TEST_CASE( SelfCheck )
{
    std::unique_ptr<BOARD> board = KI_TEST::ReadBoardFromFileOrStream(
            ( dataDir() / "field_test.kicad_pcb" ).string() );
    BOOST_REQUIRE( board );
    board->BuildConnectivity();

    FIELD_DEF    def;
    FIELD_EDITOR ed( def );
    ed.DropHub( board->FindFootprintByReference( wxS( "U1" ) )->GetPosition() );

    auto scene = std::make_shared<FIELD_SCENE>();
    BOOST_REQUIRE( FieldBuildScene( board.get(), def, {}, *scene ) );

    std::unique_ptr<fp::Planner> planner;
    std::string                  key;
    std::shared_ptr<FIELD_RESULT> result = FIELD_WORKER::PlanNow( scene, scene->m_shapes, planner,
                                                                  key );
    BOOST_REQUIRE( result->Ok() );

    fp::Plan same = result->m_plan;
    BOOST_CHECK_EQUAL( FieldSelfCheck( same, *scene ), 0 );
    BOOST_CHECK_EQUAL( same.done, result->m_plan.done );

    // One signal net with copper of its own: its tracks gone
    fp::Plan    cut = result->m_plan;
    std::string victim;

    for( fp::NetPlan& np : cut.nets )
    {
        const bool signal = std::find( scene->m_signals.begin(), scene->m_signals.end(),
                                       wxString::FromUTF8( np.name ) )
                            != scene->m_signals.end();

        if( signal && np.tracks.size() >= 2 )
        {
            victim = np.name;
            np.tracks.clear();
            break;
        }
    }

    BOOST_REQUIRE( !victim.empty() );

    const int taken = FieldSelfCheck( cut, *scene );

    BOOST_CHECK_GT( taken, 0 );
    BOOST_CHECK_EQUAL( cut.done, result->m_plan.done - taken );
    BOOST_CHECK_EQUAL( cut.copper_unjoined, result->m_plan.copper_unjoined + taken );

    const FIELD_METERS m = FieldMeters( cut, *scene, board.get() );
    bool               listed = false;

    for( const FIELD_METERS::LEFT& l : m.m_leftOut )
        listed |= l.m_net == wxString::FromUTF8( victim );

    BOOST_CHECK( listed );
    BOOST_CHECK_EQUAL( m.m_copperUnjoined, cut.copper_unjoined );
    BOOST_CHECK_EQUAL( m.m_connections,
                       FieldMeters( result->m_plan, *scene, board.get() ).m_connections - taken );
}


/**
 * A warm drag ending in a cold plan, as the tool plans while a hub is dragged and the blend
 * dial turned: every move planned warm on the kept planner, the release cold; the cold plan
 * routes the small board completely, and Route after it (cold, self-checked) is DRC clean.
 */
BOOST_AUTO_TEST_CASE( WarmDrag )
{
    FIELD_DRIVE drive;
    BOOST_REQUIRE( drive.Run( dataDir() / "drive_drag.json", tempOut( "warm_drag" ) ) );

    for( size_t from : { (size_t) 0, (size_t) 5 } )
    {
        const json drag = stepOf( drive, "drag", from );

        BOOST_TEST_CONTEXT( "drag from step " << from )
        {
            BOOST_REQUIRE( drag["ok"].get<bool>() );
            BOOST_REQUIRE_GE( drag["steps"].size(), 4 );

            for( const json& st : drag["steps"] )
            {
                BOOST_CHECK( st["ok"].get<bool>() );
                BOOST_CHECK( st["warm"].get<bool>() );
                BOOST_CHECK( st["reused"].get<bool>() );   // the board's preparation kept
                BOOST_CHECK_LE( st["connections"].get<int>(), st["needed"].get<int>() );
            }

            const json rel = drag["release"];

            BOOST_CHECK( !rel["warm"].get<bool>() );
            BOOST_CHECK( rel["reused"].get<bool>() );
            BOOST_CHECK_EQUAL( rel["connections"].get<int>(), rel["needed"].get<int>() );
        }
    }

    // The hub let go stays where it was let go (shapes do not belong to parts)
    const FIELD_DEF& def = drive.Field()->Def();
    BOOST_REQUIRE_GE( def.m_shapes.size(), 2 );
    BOOST_CHECK( def.m_shapes[1].m_points.front() == fromMm( 27, 24 ) );
    BOOST_CHECK_EQUAL( def.m_blend, 3.0 );

    const json routed = stepOf( drive, "route", 6 );

    BOOST_REQUIRE( routed["ok"].get<bool>() );
    BOOST_CHECK( !routed["warm"].get<bool>() );
    BOOST_CHECK_EQUAL( routed["connections"].get<int>(), routed["needed"].get<int>() );
    checkOnBoard( routed, stepOf( drive, "drc", 6 ) );
}


/**
 * Keys Mini (copied into qa data from the field playground): a hub on U1, an S tail to J4
 * and its band of 18 nets: 32 of 32 signal and 9 of 9 rail, as the core gets from its
 * pattern; DRC clean, all of it on the board as KiCad counts it, saved and loaded the same.
 * The band's crossings at the hub are each named, and the pin swaps that would remove them
 * are said in words.
 */
BOOST_AUTO_TEST_CASE( KeysMini )
{
    FIELD_DRIVE drive;
    BOOST_REQUIRE( drive.Run( dataDir() / "drive_keys_mini.json", tempOut( "keys_mini" ) ) );

    const json routed = stepOf( drive, "route" );

    BOOST_REQUIRE( routed["ok"].get<bool>() );
    BOOST_CHECK_EQUAL( routed["signal_of"].get<int>(), 32 );
    BOOST_CHECK_EQUAL( routed["signal_missing"].get<int>(), 0 );
    BOOST_CHECK_EQUAL( routed["rail_of"].get<int>(), 9 );
    BOOST_CHECK_EQUAL( routed["rail_missing"].get<int>(), 0 );
    BOOST_REQUIRE_EQUAL( routed["bands"].size(), 1 );

    const json band = routed["bands"][0];

    BOOST_CHECK_EQUAL( band["lanes"].get<int>(), 18 );
    BOOST_CHECK_EQUAL( band["to"].get<std::string>(), "J4" );
    BOOST_CHECK_EQUAL( (int) band["crossings"].size(), band["hub_order_crossings"].get<int>() );

    // (the result lists the first problems; problem_kinds counts them all)
    BOOST_CHECK_EQUAL( routed["problem_kinds"].value( "band crossing at the hub", 0 ),
                       band["hub_order_crossings"].get<int>() );

    // Swaps: words in the pane, never applied (the band's nets and pads are as they were)
    if( !band["swap_plan"].empty() )
    {
        bool said = false;

        for( const json& line : routed["band_lines"] )
            said |= line.get<std::string>().find( "pin swaps" ) != std::string::npos;

        BOOST_CHECK( said );
        BOOST_CHECK_LT( band["crossings_after_plan"].get<int>(),
                        band["hub_order_crossings"].get<int>() );
    }

    checkOnBoard( routed, stepOf( drive, "drc" ) );

    const json reload = stepOf( drive, "reload" );
    BOOST_CHECK( reload["same_description"].get<bool>() );
    BOOST_CHECK( reload["same_copper"].get<bool>() );
    BOOST_CHECK( !reload["needs_replan"].get<bool>() );
}


/**
 * The peel gather: on Keys Mini's band, P9 beside it takes /MK8 and /BR8 off J4 (as in the
 * core's keys_peel fixture).  The band names J4's 16 nets and those two; Shift+J on their pads
 * peels them off on the way (to P9, found from their pads): 32 of 32 signal, as the core gets.
 * The peel is in the field's description and comes back from the file the same; Shift+J again
 * stops the peel, and J with J4's 16 nets alone takes them off the band (and they are left out).
 */
BOOST_AUTO_TEST_CASE( Peel )
{
    FIELD_DRIVE drive;
    BOOST_REQUIRE( drive.Run( dataDir() / "drive_keys_peel.json", tempOut( "keys_peel" ) ) );

    const json on = stepOf( drive, "peel" );

    BOOST_REQUIRE( on["ok"].get<bool>() );
    BOOST_CHECK( on["on"].get<bool>() );

    const json routed = stepOf( drive, "route" );

    BOOST_REQUIRE( routed["ok"].get<bool>() );
    BOOST_REQUIRE_EQUAL( routed["bands"].size(), 1 );
    BOOST_CHECK_EQUAL( routed["bands"][0]["peeled"].get<int>(), 2 );
    BOOST_CHECK_GE( routed["signal_of"].get<int>() - routed["signal_missing"].get<int>(), 31 );
    checkOnBoard( routed, stepOf( drive, "drc" ) );

    const json reload = stepOf( drive, "reload" );

    BOOST_CHECK( reload["same_description"].get<bool>() );
    BOOST_CHECK( reload["same_copper"].get<bool>() );
    BOOST_CHECK( !reload["needs_replan"].get<bool>() );

    // The peel stopped and the two nets off the band: the plan has no peel
    const json off = stepOf( drive, "peel", 5 );
    const json again = stepOf( drive, "route", 6 );

    BOOST_CHECK( !off["on"].get<bool>() );
    BOOST_REQUIRE( again["ok"].get<bool>() );
    BOOST_CHECK_EQUAL( again["bands"][0]["peeled"].get<int>(), 0 );

    // Without the peel P9's nets are not band nets (J4 does not have them); the crowded hub
    // used to leave them out, and the engine's last stage now lands them: never fewer with
    // the peel
    BOOST_CHECK_GE( routed["connections"].get<int>(), again["connections"].get<int>() );
}


/**
 * A peel on a band: Shift+J on a band net's pad on, again off; not on a plain tail, nor for a
 * net off the band; kept in the description's JSON (the nets by name) and read back the same.
 * In the planner's terms the peel goes to the part the net's pad nearest the band is on, and
 * the band ends on J1, where its riding nets' other pads are.
 */
BOOST_AUTO_TEST_CASE( PeelGestures )
{
    std::unique_ptr<BOARD> board = KI_TEST::ReadBoardFromFileOrStream(
            ( dataDir() / "field_test.kicad_pcb" ).string() );
    BOOST_REQUIRE( board );

    FOOTPRINT* u1 = board->FindFootprintByReference( wxS( "U1" ) );
    BOOST_REQUIRE( u1 );

    FIELD_DEF    def;
    FIELD_EDITOR ed( def );

    ed.DropHub( u1->GetPosition() );
    ed.PenClick( u1->GetPosition() );
    ed.PenClick( fromMm( 5, 15 ) );
    BOOST_REQUIRE( ed.PenFinish() );
    BOOST_REQUIRE( def.m_shapes[1].IsTail() );
    BOOST_CHECK( !ed.TogglePeelNet( 1, wxS( "T1" ) ) );   // a plain tail

    // S1..S8 run U1 to J1; T1 runs U1 to R1, beside the band
    BOOST_REQUIRE( ed.SetBand( 1, { wxS( "S1" ), wxS( "S2" ), wxS( "S3" ), wxS( "S4" ), wxS( "S5" ),
                                    wxS( "S6" ), wxS( "S7" ), wxS( "S8" ), wxS( "T1" ) } ) );

    BOOST_CHECK( !ed.TogglePeelNet( 0, wxS( "T1" ) ) );   // a hub
    BOOST_CHECK( !ed.TogglePeelNet( 1, wxS( "T2" ) ) );   // not a band net
    BOOST_CHECK( ed.TogglePeelNet( 1, wxS( "T1" ) ) );
    BOOST_REQUIRE_EQUAL( def.m_shapes[1].m_peels.size(), 1 );
    BOOST_CHECK( def.m_shapes[1].m_peels[0].m_nets == std::vector<wxString>( { wxS( "T1" ) } ) );

    FIELD_DEF again;
    BOOST_REQUIRE( again.FromJson( def.ToJson() ) );
    BOOST_CHECK( again == def );
    BOOST_CHECK( def.ToJson().find( "\"peels\"" ) != std::string::npos );

    // In the planner's terms: a fan into J1, a peel gather from the band to R1 with T1
    FIELD_SHAPES shapes;
    BOOST_REQUIRE( FieldShapes( def, shapes, nullptr, board.get() ) );

    int peels = 0;
    int fans = 0;

    for( const fp::GatherSpec& g : shapes.m_spec.gathers )
    {
        if( g.peel )
        {
            peels++;
            BOOST_CHECK_EQUAL( g.to, "R1" );
            BOOST_CHECK_EQUAL( g.from, utf8( def.m_shapes[1].m_id ) );
            BOOST_CHECK( g.nets == std::vector<std::string>( { "T1" } ) );
        }
        else if( g.from == utf8( def.m_shapes[1].m_id ) )
        {
            fans++;
            BOOST_CHECK_EQUAL( g.to, "J1" );
        }
    }

    BOOST_CHECK_EQUAL( peels, 1 );
    BOOST_CHECK_EQUAL( fans, 1 );
    BOOST_CHECK_EQUAL( shapes.m_spec.shapes[1].band.nets.size(), 9 );

    BOOST_CHECK( ed.TogglePeelNet( 1, wxS( "T1" ) ) );   // off again
    BOOST_CHECK( def.m_shapes[1].m_peels.empty() );

    // T1 off the band takes nothing else with it; the band gone, no peels
    BOOST_CHECK( ed.TogglePeelNet( 1, wxS( "T1" ) ) );
    BOOST_CHECK( ed.ToggleBandNet( 1, wxS( "T1" ) ) );
    BOOST_CHECK( def.m_shapes[1].m_peels.empty() );
    BOOST_CHECK_EQUAL( def.m_shapes[1].m_bandNets.size(), 8 );
    BOOST_CHECK( ed.SetBand( 1, {} ) );
    BOOST_CHECK( !ed.TogglePeelNet( 1, wxS( "S1" ) ) );
}


/**
 * A description saved before shapes stopped belonging to parts: a hub snapped to U1 and its
 * tail ending on J1 with a band (true), and a peel to R1 by part.  It loads; with the board it
 * is converted once by the old rule (the band's nets the signal nets U1 shares with J1, the
 * peel's those U1 shares with R1) and the parts are let go: the save has no snaps and no parts,
 * the band and the peel are lists of names, and the planner gets what the same field drawn in
 * the new form gets.  The field's own save converts it too.
 */
BOOST_AUTO_TEST_CASE( MigratesOldSave )
{
    std::unique_ptr<BOARD> board = KI_TEST::ReadBoardFromFileOrStream(
            ( dataDir() / "field_test.kicad_pcb" ).string() );
    BOOST_REQUIRE( board );
    board->BuildConnectivity();

    FOOTPRINT* u1 = board->FindFootprintByReference( wxS( "U1" ) );
    FOOTPRINT* j1 = board->FindFootprintByReference( wxS( "J1" ) );
    BOOST_REQUIRE( u1 && j1 );

    // The old save, as version 2 wrote it (the UUIDs are not this board's: found by reference)
    const VECTOR2I end = fromMm( 5, 15 );
    VECTOR2I       off = end - j1->GetPosition();
    RotatePoint( off, -j1->GetOrientation() );

    auto pt = []( const VECTOR2I& p ) { return json::array( { p.x, p.y } ); };

    json old;
    old["version"] = 2;
    old["blend"] = 0;
    old["shapes"] = json::array(
            { { { "kind", "hub" }, { "id", "hub1" }, { "points", json::array( { pt( u1->GetPosition() ) } ) },
                { "snaps", json::array( { { { "index", 0 }, { "fp", "00000000-0000-0000-0000-00000000abcd" },
                                            { "ref", "U1" }, { "offset", pt( VECTOR2I() ) } } } ) } },
              { { "kind", "stroke" }, { "id", "stroke1" }, { "from", "hub1" }, { "band", true },
                { "fan", 4 },
                { "points", json::array( { pt( u1->GetPosition() ), pt( end ) } ) },
                { "snaps", json::array( { { { "index", 1 }, { "fp", "00000000-0000-0000-0000-00000000abce" },
                                            { "ref", "J1" }, { "offset", pt( off ) } } } ) },
                { "peels", json::array( { { { "fp", "00000000-0000-0000-0000-00000000abcf" },
                                            { "ref", "R1" }, { "nets", json::array() },
                                            { "approach", 0.6 } } } ) } } } );

    FIELD_DEF def;
    BOOST_REQUIRE( def.FromJson( old.dump() ) );
    BOOST_REQUIRE_EQUAL( def.m_shapes.size(), 2 );
    BOOST_CHECK( def.HasOldParts() );
    BOOST_CHECK( !def.m_shapes[1].IsBand() );   // not yet: its nets come from the parts

    // Unconverted, a save keeps what the old one said (nothing is lost before a board is there)
    {
        FIELD_DEF kept;
        BOOST_REQUIRE( kept.FromJson( def.ToJson() ) );
        BOOST_CHECK( kept == def );
    }

    BOOST_REQUIRE( FieldMigrate( def, board.get() ) );
    BOOST_CHECK( !def.HasOldParts() );
    BOOST_CHECK( !FieldMigrate( def, board.get() ) );   // once

    const FIELD_SHAPE& band = def.m_shapes[1];

    BOOST_CHECK( band.m_bandNets
                 == std::vector<wxString>( { wxS( "S1" ), wxS( "S2" ), wxS( "S3" ), wxS( "S4" ),
                                             wxS( "S5" ), wxS( "S6" ), wxS( "S7" ), wxS( "S8" ),
                                             wxS( "T1" ) } ) );
    BOOST_REQUIRE_EQUAL( band.m_peels.size(), 1 );
    BOOST_CHECK( band.m_peels[0].m_nets == std::vector<wxString>( { wxS( "T1" ) } ) );

    const std::string text = def.ToJson();
    BOOST_CHECK( text.find( "snaps" ) == std::string::npos );
    BOOST_CHECK( text.find( "\"ref\"" ) == std::string::npos );
    BOOST_CHECK( text.find( "\"fp\"" ) == std::string::npos );
    BOOST_CHECK( text.find( R"("band":["S1","S2","S3","S4","S5","S6","S7","S8","T1"])" )
                 != std::string::npos );

    // The same field drawn in the new form plans the same
    FIELD_DEF    fresh;
    FIELD_EDITOR ed( fresh );

    ed.DropHub( u1->GetPosition() );
    ed.PenClick( u1->GetPosition() );
    ed.PenClick( end );
    BOOST_REQUIRE( ed.PenFinish() );
    fresh.m_shapes[1].m_fan = 4;
    BOOST_REQUIRE( ed.SetBand( 1, band.m_bandNets ) );
    BOOST_REQUIRE( ed.TogglePeelNet( 1, wxS( "T1" ) ) );
    BOOST_CHECK( fresh == def );

    // The field's own save converts an old description when it is on a board
    PCB_ROUTE_FIELD* field = new PCB_ROUTE_FIELD( board.get() );
    board->Add( field, ADD_MODE::APPEND );

    FIELD_DEF oldDef;
    BOOST_REQUIRE( oldDef.FromJson( old.dump() ) );
    field->SetDef( oldDef );

    const std::string saved = field->ToJson();
    BOOST_CHECK( saved.find( "snaps" ) == std::string::npos );
    BOOST_CHECK( saved.find( R"("band":["S1",)" ) != std::string::npos );
}


/// A file's text.
static std::string fileText( const fs::path& aPath )
{
    std::ifstream in( aPath, std::ios::binary );
    return std::string( ( std::istreambuf_iterator<char>( in ) ), std::istreambuf_iterator<char>() );
}


static wxString wxPath( const fs::path& aPath )
{
    return wxString::FromUTF8( aPath.string() );
}


/**
 * kicad-cli pcb route-field (PCBNEW_JOBS_HANDLER::JobRouteField) on the band case: the field
 * file field_band.json is drive_band.json's field drawn with the tool's gestures, and the job's
 * report counts what FieldDrive gets for it (connections per class, left out, bands, problems,
 * DRC), DRC clean with KiCad's counts matching the plan's.  --save-field keeps the field in the
 * output and without it the copper is plain; --strict makes the nets left out an exit code; the
 * input is never written unless asked.
 */
BOOST_AUTO_TEST_CASE( CliRouteField )
{
    const fs::path out = tempOut( "cli" );
    const fs::path board = dataDir() / "field_test.kicad_pcb";
    const fs::path fieldFile = dataDir() / "field_band.json";

    fs::create_directories( out );

    // The field file reads as the field the drive draws
    FIELD_DEF fromFile;
    wxString  why;

    BOOST_REQUIRE_MESSAGE( FieldDefFromFile( fileText( fieldFile ), fromFile, why ), utf8( why ) );

    {
        std::unique_ptr<BOARD> brd = KI_TEST::ReadBoardFromFileOrStream( board.string() );
        BOOST_REQUIRE( brd );

        const VECTOR2I u1 = brd->FindFootprintByReference( wxS( "U1" ) )->GetPosition();
        FIELD_DEF      drawn;
        FIELD_EDITOR   ed( drawn );

        ed.DropHub( u1 );
        ed.PenClick( u1 );
        ed.PenClick( fromMm( 5, 15 ) );
        BOOST_REQUIRE( ed.PenFinish() );
        drawn.m_shapes[1].m_fan = 4;
        BOOST_REQUIRE( ed.SetBand( 1, { wxS( "S1" ), wxS( "S2" ), wxS( "S3" ), wxS( "S4" ),
                                        wxS( "S5" ), wxS( "S6" ), wxS( "S7" ), wxS( "S8" ) } ) );
        BOOST_CHECK( drawn == fromFile );

        // And back: the file form round trips
        FIELD_DEF again;
        BOOST_REQUIRE( FieldDefFromFile( FieldDefToFile( fromFile ).dump(), again, why ) );
        BOOST_CHECK( again == fromFile );
    }

    // FieldDrive on the same field
    FIELD_DRIVE drive;
    BOOST_REQUIRE( drive.Run( dataDir() / "drive_band.json", out / "drive" ) );

    const json routed = drive.Step( 2 );
    const json drcDrive = drive.Step( 3 );

    BOOST_REQUIRE( routed["ok"].get<bool>() );

    const std::string inputBefore = fileText( board );

    auto run = [&]( const fs::path& aOut, bool aSaveField, bool aStrict, bool aOverwrite = false )
               {
                   PCBNEW_JOBS_HANDLER                  handler( nullptr );
                   std::unique_ptr<JOB_PCB_ROUTE_FIELD> job = std::make_unique<JOB_PCB_ROUTE_FIELD>();

                   job->m_filename = wxPath( board );
                   job->m_fieldFile = wxPath( fieldFile );
                   job->m_outputBoard = wxPath( aOut );
                   job->m_reportPath = wxPath( out / ( aOut.stem().string() + ".json" ) );
                   job->m_planPath = wxPath( out / "plan.json" );
                   job->m_scenePath = wxPath( out / "scene.json" );
                   job->m_saveField = aSaveField;
                   job->m_strict = aStrict;
                   job->m_overwriteInput = aOverwrite;
                   return handler.JobRouteField( job.get() );
               };

    BOOST_REQUIRE_EQUAL( run( out / "saved.kicad_pcb", true, false ), CLI::EXIT_CODES::SUCCESS );

    const json  report = loadJobText( out / "saved.json" );
    const json& route = report["route"];
    const json& drc = report["drc"];
    const json& sum = report["summary"];

    BOOST_CHECK( report["ok"].get<bool>() );
    BOOST_CHECK_EQUAL( report["field_source"].get<std::string>(), "file" );

    // The counts FieldDrive gets
    for( const char* key : { "connections", "needed", "signal_of", "signal_missing", "rail_of",
                             "rail_missing", "ground_pads", "ground_unjoined", "tracks", "vias" } )
    {
        BOOST_TEST_CONTEXT( key )
        {
            BOOST_CHECK_EQUAL( route[key].get<int>(), routed[key].get<int>() );
        }
    }

    BOOST_CHECK_EQUAL( route["left_out"].size(), routed["left_out"].size() );
    BOOST_CHECK( route["problem_kinds"] == routed["problem_kinds"] );
    BOOST_REQUIRE_EQUAL( route["bands"].size(), 1 );
    BOOST_CHECK_EQUAL( route["bands"][0]["lanes"].get<int>(), 8 );
    BOOST_CHECK_EQUAL( route["bands"][0]["to"].get<std::string>(), "J1" );

    BOOST_CHECK_EQUAL( sum["signal"]["done"].get<int>(),
                       routed["signal_of"].get<int>() - routed["signal_missing"].get<int>() );
    BOOST_CHECK_EQUAL( sum["signal"]["of"].get<int>(), routed["signal_of"].get<int>() );
    BOOST_CHECK_EQUAL( sum["rail"]["done"].get<int>(),
                       routed["rail_of"].get<int>() - routed["rail_missing"].get<int>() );
    BOOST_CHECK_EQUAL( sum["left_out"].get<int>(), (int) routed["left_out"].size() );

    // Every left-out net says why and where
    for( const json& l : route["left_out"] )
    {
        BOOST_CHECK( !l["reason"].get<std::string>().empty() );
        BOOST_CHECK( l.contains( "at" ) );
    }

    // DRC as the drive has it, and clean
    checkOnBoard( route, drc );
    BOOST_CHECK_EQUAL( drc["errors"].get<int>(), drcDrive["errors"].get<int>() );
    BOOST_CHECK( drc["unconnected"] == drcDrive["unconnected"] );
    BOOST_CHECK_EQUAL( drc["signal_connected"].get<int>(), drcDrive["signal_connected"].get<int>() );

    // The plan and the scene, as asked
    BOOST_CHECK( json::parse( fileText( out / "plan.json" ), nullptr, false ).is_object() );
    BOOST_CHECK( json::parse( fileText( out / "scene.json" ), nullptr, false ).is_object() );

    // --save-field: the field in the output, as the tool keeps it; read back, the same shapes
    {
        const std::string text = fileText( out / "saved.kicad_pcb" );
        BOOST_CHECK( text.find( "(custom_property \"kicad_route_field\"" ) != std::string::npos );

        std::unique_ptr<BOARD> back = KI_TEST::ReadBoardFromFileOrStream( ( out / "saved.kicad_pcb" ).string() );
        PCB_ROUTE_FIELD*       field = nullptr;

        for( PCB_GENERATOR* gen : back ? back->Generators() : std::deque<PCB_GENERATOR*>() )
            field = field ? field : dynamic_cast<PCB_ROUTE_FIELD*>( gen );

        BOOST_REQUIRE( field );
        BOOST_CHECK( field->Def() == fromFile );
        BOOST_CHECK_EQUAL( field->Connections(), route["connections"].get<int>() );
    }

    // Without it: plain copper, the same count of tracks and vias
    BOOST_REQUIRE_EQUAL( run( out / "plain.kicad_pcb", false, false ), CLI::EXIT_CODES::SUCCESS );
    BOOST_CHECK( fileText( out / "plain.kicad_pcb" ).find( "kicad_route_field" ) == std::string::npos );
    BOOST_CHECK_EQUAL( loadJobText( out / "plain.json" )["route"]["items"].get<int>(),
                       route["items"].get<int>() );

    // --strict: nets left out are a nonzero exit (the board is still written)
    const int strict = run( out / "strict.kicad_pcb", false, true );

    if( route["left_out"].empty() && drc["errors"].get<int>() == 0 )
        BOOST_CHECK_EQUAL( strict, CLI::EXIT_CODES::SUCCESS );
    else
        BOOST_CHECK_EQUAL( strict, CLI::EXIT_CODES::ERR_RC_VIOLATIONS );

    BOOST_CHECK( fs::exists( out / "strict.kicad_pcb" ) );
    BOOST_CHECK( !loadJobText( out / "strict.json" )["strict_failures"].empty()
                 || strict == CLI::EXIT_CODES::SUCCESS );

    // The input is never the output unless asked
    BOOST_CHECK_EQUAL( run( board, false, false ), CLI::EXIT_CODES::ERR_INVALID_OUTPUT_CONFLICT );
    BOOST_CHECK( fileText( board ) == inputBefore );
}


/// Where a footprint is (mm), or nothing.
static std::optional<VECTOR2D> footAt( const BOARD* aBoard, const char* aRef )
{
    const FOOTPRINT* foot = aBoard ? aBoard->FindFootprintByReference( wxString::FromUTF8( aRef ) )
                                   : nullptr;

    if( !foot )
        return std::nullopt;

    return VECTOR2D( pcbIUScale.IUTomm( foot->GetPosition().x ),
                     pcbIUScale.IUTomm( foot->GetPosition().y ) );
}


/// Dock Mini's R1 where the fixture has it (mm).
static const VECTOR2D DOCK_R1( 16, 13.3001 );


/**
 * The router may move a part (core 1be314e): on Dock Mini a hub on U1 and a stroke down its west
 * side leave MCU_USB_DM out with every part where it is; the planner moves R1 0.5 mm down and
 * lands it.  The report says so in words, R1 is there on the board, nothing is left out, and
 * KiCad's DRC (courtyard overlaps as errors, the zones refilled) finds nothing, with every
 * ground pad on the plane.  Routed again from the moved board nothing moves (no drift).
 */
BOOST_AUTO_TEST_CASE( MovesAPart )
{
    FIELD_DRIVE drive;
    BOOST_REQUIRE( drive.Run( dataDir() / "drive_dock_move.json", tempOut( "dock_move" ) ) );

    // Courtyard overlaps are errors on this board: a move onto another part would fail DRC
    BOOST_CHECK_EQUAL( drive.Board()->GetDesignSettings().GetSeverity( DRCE_OVERLAPPING_FOOTPRINTS ),
                       RPT_SEVERITY_ERROR );

    const json routed = drive.Step( 2 );
    const json drc = drive.Step( 3 );

    BOOST_REQUIRE( routed["ok"].get<bool>() );
    BOOST_REQUIRE_EQUAL( routed["moves"].size(), 1 );

    const json& mv = routed["moves"][0];

    BOOST_CHECK_EQUAL( mv["ref"].get<std::string>(), "R1" );
    BOOST_CHECK_SMALL( mv["dy"].get<double>() - 0.5, 1e-9 );
    BOOST_CHECK_SMALL( mv["dx"].get<double>(), 1e-9 );
    BOOST_CHECK_SMALL( mv["rotate"].get<double>(), 1e-9 );
    BOOST_CHECK_EQUAL( mv["words"].get<std::string>(), "R1 moved 0.5 mm down: lands MCU_USB_DM" );

    // Nothing left out, all of it on the board as KiCad counts it, DRC clean
    BOOST_CHECK( routed["left_out"].empty() );
    BOOST_CHECK_EQUAL( routed["signal_missing"].get<int>(), 0 );
    BOOST_CHECK_EQUAL( routed["rail_missing"].get<int>(), 0 );
    BOOST_CHECK_EQUAL( routed["connections"].get<int>(), routed["needed"].get<int>() );
    checkOnBoard( routed, drc );
    BOOST_CHECK_EQUAL( drc["unconnected_total"].get<int>(), 0 );
    BOOST_CHECK( drc["by_kind"].empty() );

    // The reload: the moved board is the field's board (no replan asked for)
    const json reload = drive.Step( 4 );

    BOOST_CHECK( reload["same_description"].get<bool>() );
    BOOST_CHECK( reload["same_copper"].get<bool>() );
    BOOST_CHECK( !reload["needs_replan"].get<bool>() );

    // Routed again: the moved place is the start, nothing moves, the same count
    const json again = drive.Step( 5 );

    BOOST_REQUIRE( again["ok"].get<bool>() );
    BOOST_CHECK( again["moves"].empty() );
    BOOST_CHECK( again["left_out"].empty() );
    checkOnBoard( again, drive.Step( 6 ) );

    std::optional<VECTOR2D> r1 = footAt( drive.Board(), "R1" );

    BOOST_REQUIRE( r1 );
    BOOST_CHECK_SMALL( r1->x - DOCK_R1.x, 1e-6 );
    BOOST_CHECK_SMALL( r1->y - ( DOCK_R1.y + 0.5 ), 1e-6 );

    // And saved so
    std::unique_ptr<BOARD> out = KI_TEST::ReadBoardFromFileOrStream( drive.OutBoard().string() );
    r1 = footAt( out.get(), "R1" );

    BOOST_REQUIRE( r1 );
    BOOST_CHECK_SMALL( r1->y - ( DOCK_R1.y + 0.5 ), 1e-6 );
}


/// The same with Move parts off: R1 stays, MCU_USB_DM is left out (and says why), DRC clean.
BOOST_AUTO_TEST_CASE( MovePartsOff )
{
    FIELD_DRIVE drive;
    BOOST_REQUIRE( drive.Run( dataDir() / "drive_dock_nomove.json", tempOut( "dock_nomove" ) ) );

    const json routed = drive.Step( 2 );
    const json drc = drive.Step( 3 );

    BOOST_REQUIRE( routed["ok"].get<bool>() );
    BOOST_CHECK( routed["moves"].empty() );
    BOOST_REQUIRE_EQUAL( routed["left_out"].size(), 1 );
    BOOST_CHECK_EQUAL( routed["left_out"][0]["net"].get<std::string>(), "MCU_USB_DM" );
    BOOST_CHECK_EQUAL( drc["errors"].get<int>(), 0 );
    BOOST_CHECK_EQUAL( drc["unconnected"].value( "ground", 0 ), 0 );
    BOOST_CHECK( !drive.Field()->Def().m_settings.m_moveParts );

    std::optional<VECTOR2D> r1 = footAt( drive.Board(), "R1" );

    BOOST_REQUIRE( r1 );
    BOOST_CHECK_SMALL( r1->x - DOCK_R1.x, 1e-6 );
    BOOST_CHECK_SMALL( r1->y - DOCK_R1.y, 1e-6 );
}


/**
 * kicad-cli pcb route-field on the Dock case: by default R1 moves (in the output board and the
 * report's "moves", in words); --no-move-parts leaves it where it is and the net out.
 */
BOOST_AUTO_TEST_CASE( CliMoveParts )
{
    const fs::path out = tempOut( "cli_moves" );
    const fs::path board = dataDir() / "dock-mini" / "dock-mini.kicad_pcb";

    fs::create_directories( out );

    auto run = [&]( const char* aName, bool aNoMove )
               {
                   PCBNEW_JOBS_HANDLER                  handler( nullptr );
                   std::unique_ptr<JOB_PCB_ROUTE_FIELD> job = std::make_unique<JOB_PCB_ROUTE_FIELD>();

                   job->m_filename = wxPath( board );
                   job->m_fieldFile = wxPath( dataDir() / "field_dock.json" );
                   job->m_outputBoard = wxPath( out / ( std::string( aName ) + ".kicad_pcb" ) );
                   job->m_reportPath = wxPath( out / ( std::string( aName ) + ".json" ) );
                   job->m_noMoveParts = aNoMove;
                   return handler.JobRouteField( job.get() );
               };

    // Moved
    BOOST_REQUIRE_EQUAL( run( "moved", false ), CLI::EXIT_CODES::SUCCESS );

    const json moved = loadJobText( out / "moved.json" );

    BOOST_CHECK( moved["move_parts"].get<bool>() );
    BOOST_REQUIRE_EQUAL( moved["moves"].size(), 1 );
    BOOST_CHECK_EQUAL( moved["moves"][0]["ref"].get<std::string>(), "R1" );
    BOOST_CHECK_EQUAL( moved["moves"][0]["words"].get<std::string>(),
                       "R1 moved 0.5 mm down: lands MCU_USB_DM" );
    BOOST_CHECK_EQUAL( moved["summary"]["moves"].get<int>(), 1 );
    BOOST_CHECK_EQUAL( moved["summary"]["left_out"].get<int>(), 0 );
    BOOST_CHECK_EQUAL( moved["summary"]["drc_errors"].get<int>(), 0 );
    BOOST_CHECK( moved["summary"]["unconnected"].empty() );

    {
        std::unique_ptr<BOARD> b = KI_TEST::ReadBoardFromFileOrStream( ( out / "moved.kicad_pcb" ).string() );
        std::optional<VECTOR2D> r1 = footAt( b.get(), "R1" );

        BOOST_REQUIRE( r1 );
        BOOST_CHECK_SMALL( r1->y - ( DOCK_R1.y + 0.5 ), 1e-6 );
    }

    // --no-move-parts
    BOOST_REQUIRE_EQUAL( run( "kept", true ), CLI::EXIT_CODES::SUCCESS );

    const json kept = loadJobText( out / "kept.json" );

    BOOST_CHECK( !kept["move_parts"].get<bool>() );
    BOOST_CHECK( kept["moves"].empty() );
    BOOST_CHECK_EQUAL( kept["summary"]["moves"].get<int>(), 0 );
    BOOST_CHECK_EQUAL( kept["summary"]["left_out"].get<int>(), 1 );
    BOOST_CHECK_EQUAL( kept["summary"]["drc_errors"].get<int>(), 0 );

    {
        std::unique_ptr<BOARD> b = KI_TEST::ReadBoardFromFileOrStream( ( out / "kept.kicad_pcb" ).string() );
        std::optional<VECTOR2D> r1 = footAt( b.get(), "R1" );

        BOOST_REQUIRE( r1 );
        BOOST_CHECK_SMALL( r1->y - DOCK_R1.y, 1e-6 );
    }
}



/**
 * A board on the power-plane stack (core 2e63aa7): a hub on its MCU, routed, the zones refilled,
 * KiCad's DRC, reloaded.  Nothing is left out; hops are on F.Cu and lanes on B.Cu; every pad of
 * the ground and of the power plane's rail reaches its plane (the plan's count and KiCad's, with
 * the zones refilled: real copper); the plane's zone was added on In2.Cu; DRC finds no error and
 * nothing of the field's nets unconnected; the reload is the same board.
 */
static void checkPowerStack( const char* aJob, const char* aOut, const char* aPowerNet,
                             int aOtherUnconnected )
{
    FIELD_DRIVE drive;
    BOOST_REQUIRE( drive.Run( dataDir() / aJob, tempOut( aOut ) ) );

    const json routed = drive.Step( 1 );
    const json drc = drive.Step( 2 );
    const json reload = drive.Step( 3 );

    BOOST_REQUIRE( routed["ok"].get<bool>() );
    BOOST_CHECK_EQUAL( routed["stack"].get<std::string>(), "power-plane" );
    BOOST_CHECK_EQUAL( routed["layers"]["hop"].get<std::string>(), "F.Cu" );
    BOOST_CHECK_EQUAL( routed["layers"]["lane"].get<std::string>(), "B.Cu" );
    BOOST_CHECK_EQUAL( routed["layers"]["ground"].get<std::string>(), "In1.Cu" );
    BOOST_CHECK_EQUAL( routed["layers"]["power"].get<std::string>(), "In2.Cu" );
    BOOST_CHECK_EQUAL( routed["power_net"].get<std::string>(), aPowerNet );

    // Nothing left out
    BOOST_CHECK( routed["left_out"].empty() );
    BOOST_CHECK_EQUAL( routed["connections"].get<int>(), routed["needed"].get<int>() );

    // The planes: the ground's and the power plane's pads all joined
    BOOST_REQUIRE_EQUAL( routed["planes"].size(), 2 );
    BOOST_CHECK_EQUAL( routed["planes"][0]["kind"].get<std::string>(), "ground" );
    BOOST_CHECK_EQUAL( routed["planes"][1]["kind"].get<std::string>(), "power" );
    BOOST_CHECK_EQUAL( routed["planes"][1]["net"].get<std::string>(), aPowerNet );
    BOOST_CHECK_EQUAL( routed["planes"][1]["layer"].get<std::string>(), "In2.Cu" );

    for( const json& pl : routed["planes"] )
    {
        BOOST_TEST_CONTEXT( pl.dump() )
        {
            BOOST_CHECK_GT( pl["pads"].get<int>(), 0 );
            BOOST_CHECK_EQUAL( pl["unjoined"].get<int>(), 0 );
        }
    }

    // The power plane's zone added (the ground's was there)
    BOOST_REQUIRE_EQUAL( routed["zones_added"].size(), 1 );
    BOOST_CHECK_EQUAL( routed["zones_added"][0]["net"].get<std::string>(), aPowerNet );
    BOOST_CHECK_EQUAL( routed["zones_added"][0]["layer"].get<std::string>(), "In2.Cu" );

    // KiCad: no error, the field's nets (ground and the power plane among them) all connected
    // through the refilled zones
    checkOnBoard( routed, drc );
    BOOST_CHECK( drc["by_kind"].empty() );
    BOOST_CHECK_EQUAL( drc["unconnected_total"].get<int>(), aOtherUnconnected );
    BOOST_CHECK_EQUAL( drc["unconnected"].value( "other", 0 ), aOtherUnconnected );

    // No track of the field on the planes' layers, and the power plane's pads are not tracked
    for( const BOARD_ITEM* item : drive.Field()->Copper() )
    {
        if( item->Type() == PCB_VIA_T )
            continue;

        const PCB_TRACK* tr = static_cast<const PCB_TRACK*>( item );

        BOOST_CHECK( tr->GetLayer() == F_Cu || tr->GetLayer() == B_Cu );

        if( tr->GetLayer() != F_Cu && tr->GetLayer() != B_Cu )
            break;
    }

    // The reload: the same field, copper and planes
    BOOST_CHECK( reload["same_description"].get<bool>() );
    BOOST_CHECK( reload["same_copper"].get<bool>() );
    BOOST_CHECK( !reload["needs_replan"].get<bool>() );

    const json zones = reload["zones"];

    BOOST_CHECK( std::find( zones.begin(), zones.end(), std::string( aPowerNet ) + "@In2.Cu" )
                 != zones.end() );
    BOOST_CHECK( std::find( zones.begin(), zones.end(), json( "GND@In1.Cu" ) ) != zones.end() );

    // The field keeps its stack
    BOOST_CHECK( drive.Field()->Def().m_settings.m_stack == FIELD_STACK_POWER );
}


BOOST_AUTO_TEST_CASE( PowerPlaneDock )
{
    checkPowerStack( "drive_dock_power.json", "dock_power", "+5V", 0 );
}


/// G474: its CN2's shell pads are on one no-connect net, unconnected before any routing ("other").
BOOST_AUTO_TEST_CASE( PowerPlaneG474 )
{
    checkPowerStack( "drive_g474_power.json", "g474_power", "+3V3", 1 );
}


/**
 * The default stack: Dock Mini with a VBUS_C zone poured on In2.Cu (a net other than ground) and
 * no stack named routes on the power plane, In2.Cu for VBUS_C (the zone's net, not +5V, the rail
 * with the most pads), and adds no zone; without the zone the default is lanes on In2.
 */
BOOST_AUTO_TEST_CASE( PowerPlaneByDefault )
{
    {
        std::unique_ptr<BOARD> brd = KI_TEST::ReadBoardFromFileOrStream(
                ( dataDir() / "dock-mini" / "dock-mini.kicad_pcb" ).string() );
        BOOST_REQUIRE( brd );

        const FIELD_LAYERS plain = FieldLayers( brd.get(), FIELD_SETTINGS() );

        BOOST_CHECK( plain.Ok() );
        BOOST_CHECK( !plain.m_powerStack );
        BOOST_CHECK( plain.m_layer[FIELD_LANE] == In2_Cu );
        BOOST_CHECK( plain.m_layer[FIELD_HOP] == B_Cu );
        BOOST_CHECK( plain.m_layer[FIELD_GROUND] == In1_Cu );
    }

    FIELD_DRIVE drive;
    BOOST_REQUIRE( drive.Run( dataDir() / "drive_dock_power_zone.json", tempOut( "dock_power_zone" ) ) );

    const json routed = drive.Step( 2 );
    const json drc = drive.Step( 3 );

    BOOST_REQUIRE( routed["ok"].get<bool>() );
    BOOST_CHECK_EQUAL( routed["stack"].get<std::string>(), "power-plane" );
    BOOST_CHECK_EQUAL( routed["layers"]["power"].get<std::string>(), "In2.Cu" );
    BOOST_CHECK_EQUAL( routed["power_net"].get<std::string>(), "VBUS_C" );
    BOOST_CHECK( routed["zones_added"].empty() );
    BOOST_CHECK( routed["stack_words"].get<std::string>().find( "the default" ) != std::string::npos );
    BOOST_CHECK( drive.Field()->Def().m_settings.m_stack.IsEmpty() );

    BOOST_CHECK( routed["left_out"].empty() );

    for( const json& pl : routed["planes"] )
        BOOST_CHECK_EQUAL( pl["unjoined"].get<int>(), 0 );

    // The power planning phase (core 7553165): +5V, 11 pads (8 or more), gets a region of In2
    // beside the VBUS_C background
    bool fiveVolt = false;

    for( const json& pl : routed["planes"] )
        fiveVolt |= pl["net"].get<std::string>() == "+5V" && pl["kind"].get<std::string>() == "region";

    BOOST_CHECK( fiveVolt );

    // KiCad: no error, signals and the ground as planned, and since the pours (core e8fd116:
    // other nets' vias kept off the corridors, the zones filled as the core checked them) +5V's
    // region and the VBUS_C background are each one piece: nothing unconnected
    BOOST_CHECK_EQUAL( drc["errors"].get<int>(), 0 );
    BOOST_CHECK_EQUAL( drc["signal_connected"].get<int>(),
                       routed["signal_of"].get<int>() - routed["signal_missing"].get<int>() );
    BOOST_CHECK_EQUAL( drc["unconnected"].value( "ground", 0 ), 0 );
    BOOST_CHECK_EQUAL( drc["unconnected"].value( "plane", 0 ), 0 );
    BOOST_CHECK_EQUAL( drc["unconnected_total"].get<int>(), 0 );

    for( const json& pl : routed["planes"] )
    {
        if( pl["layer"].get<std::string>() == "In2.Cu" )
            BOOST_CHECK_EQUAL( pl.value( "pieces", 0 ), 1 );
    }
}


/**
 * kicad-cli pcb route-field --stack power-plane on Dock Mini with a hub on U1: the report and the
 * printed line give each plane's pads, the plane's zone is in the output board, DRC is clean;
 * --power-net names the rail; --stack lanes-in2 is today's stack, no plane added.
 */
BOOST_AUTO_TEST_CASE( CliPowerPlane )
{
    const fs::path out = tempOut( "cli_power" );
    const fs::path board = dataDir() / "dock-mini" / "dock-mini.kicad_pcb";

    fs::create_directories( out );

    auto run = [&]( const char* aName, const char* aStack, const char* aNet )
               {
                   PCBNEW_JOBS_HANDLER                  handler( nullptr );
                   std::unique_ptr<JOB_PCB_ROUTE_FIELD> job = std::make_unique<JOB_PCB_ROUTE_FIELD>();

                   job->m_filename = wxPath( board );
                   job->m_fieldFile = wxPath( dataDir() / "field_dock_hub.json" );
                   job->m_outputBoard = wxPath( out / ( std::string( aName ) + ".kicad_pcb" ) );
                   job->m_reportPath = wxPath( out / ( std::string( aName ) + ".json" ) );
                   job->m_stack = wxString::FromUTF8( aStack );
                   job->m_powerNet = wxString::FromUTF8( aNet );
                   return handler.JobRouteField( job.get() );
               };

    auto zonesOf = [&]( const char* aName )
                   {
                       std::set<std::string> z;
                       std::unique_ptr<BOARD> b = KI_TEST::ReadBoardFromFileOrStream(
                               ( out / ( std::string( aName ) + ".kicad_pcb" ) ).string() );

                       for( const ZONE* zone : b ? b->Zones() : ZONES() )
                           z.insert( utf8( zone->GetNetname() ) + "@" + utf8( b->GetLayerName( zone->GetLayer() ) ) );

                       return z;
                   };

    BOOST_REQUIRE_EQUAL( run( "power", "power-plane", "" ), CLI::EXIT_CODES::SUCCESS );

    const json power = loadJobText( out / "power.json" );
    const json& sum = power["summary"];

    BOOST_CHECK_EQUAL( power["stack"].get<std::string>(), "power-plane" );
    BOOST_CHECK_EQUAL( sum["stack"].get<std::string>(), "power-plane" );
    BOOST_REQUIRE_EQUAL( sum["planes"].size(), 2 );

    for( const json& pl : sum["planes"] )
        BOOST_CHECK_EQUAL( pl["done"].get<int>(), pl["of"].get<int>() );

    BOOST_CHECK_EQUAL( sum["planes"][1]["net"].get<std::string>(), "+5V" );
    BOOST_CHECK_EQUAL( sum["planes"][1]["layer"].get<std::string>(), "In2.Cu" );
    BOOST_CHECK_EQUAL( sum["left_out"].get<int>(), 0 );
    BOOST_CHECK_EQUAL( sum["drc_errors"].get<int>(), 0 );
    BOOST_CHECK( sum["unconnected"].empty() );
    BOOST_CHECK( power["strict_failures"].empty() );
    BOOST_CHECK_EQUAL( power["route"]["layers"]["hop"].get<std::string>(), "F.Cu" );
    BOOST_CHECK_EQUAL( power["route"]["layers"]["lane"].get<std::string>(), "B.Cu" );
    BOOST_CHECK( zonesOf( "power" ).count( "+5V@In2.Cu" ) );

    // The rail named
    BOOST_REQUIRE_EQUAL( run( "named", "power-plane", "VBUS_C" ), CLI::EXIT_CODES::SUCCESS );

    const json named = loadJobText( out / "named.json" );

    BOOST_CHECK_EQUAL( named["summary"]["planes"][1]["net"].get<std::string>(), "VBUS_C" );
    BOOST_CHECK_EQUAL( named["summary"]["drc_errors"].get<int>(), 0 );
    BOOST_CHECK( zonesOf( "named" ).count( "VBUS_C@In2.Cu" ) );

    // Today's stack: lanes on In2, no power plane, no zone added
    BOOST_REQUIRE_EQUAL( run( "lanes", "lanes-in2", "" ), CLI::EXIT_CODES::SUCCESS );

    const json lanes = loadJobText( out / "lanes.json" );

    BOOST_CHECK_EQUAL( lanes["stack"].get<std::string>(), "lanes-in2" );
    BOOST_CHECK_EQUAL( lanes["summary"]["planes"].size(), 1 );
    BOOST_CHECK_EQUAL( lanes["route"]["layers"]["lane"].get<std::string>(), "In2.Cu" );
    BOOST_CHECK( lanes["summary"]["zones_added"].empty() );
    BOOST_CHECK_EQUAL( zonesOf( "lanes" ).size(), 1 );

    // A stack that is not one
    BOOST_CHECK_EQUAL( run( "bad", "sideways", "" ), CLI::EXIT_CODES::ERR_ARGS );
}


/// The small board copied into aDir with its project, aEdit applied to the project's JSON; the
/// board's path there.
static fs::path fieldTestCopy( const fs::path& aDir, const std::function<void( json& )>& aEdit )
{
    fs::create_directories( aDir );
    fs::copy_file( dataDir() / "field_test.kicad_pcb", aDir / "field_test.kicad_pcb",
                   fs::copy_options::overwrite_existing );

    json pro = json::parse( fileText( dataDir() / "field_test.kicad_pro" ) );
    aEdit( pro );
    std::ofstream( aDir / "field_test.kicad_pro" ) << pro.dump( 2 ) << "\n";
    return aDir / "field_test.kicad_pcb";
}


/// A drive job written to aDir/aName and run there.
static void runDrive( FIELD_DRIVE& aDrive, const fs::path& aDir, const char* aName,
                      const json& aJob )
{
    fs::create_directories( aDir );
    std::ofstream( aDir / aName ) << aJob.dump( 1 ) << "\n";
    BOOST_REQUIRE( aDrive.Run( aDir / aName, aDir / "out" ) );
}


/**
 * A net class with a clearance larger than the rule reaches the scene as that net's own
 * clearance (the rule stays the Default class's: the class no longer widens every net), the
 * report lists it, and the routed board keeps it: KiCad's DRC (which applies the class) finds no
 * clearance error, and the net is not left out.
 */
BOOST_AUTO_TEST_CASE( NetClassClearance )
{
    const fs::path dir = tempOut( "net_clearance" );
    const fs::path board = fieldTestCopy( dir,
            []( json& aPro )
            {
                json wide = aPro["net_settings"]["classes"][0];
                wide["name"] = "Wide";
                wide["clearance"] = 0.5;
                wide["priority"] = 0;
                aPro["net_settings"]["classes"].push_back( wide );
                aPro["net_settings"]["netclass_patterns"].push_back(
                        { { "netclass", "Wide" }, { "pattern", "T2" } } );
            } );

    // The scene
    {
        SETTINGS_MANAGER mgr;
        mgr.LoadProject( wxString::FromUTF8( ( dir / "field_test.kicad_pro" ).string() ) );

        std::unique_ptr<BOARD> brd = KI_TEST::ReadBoardFromFileOrStream( board.string() );
        BOOST_REQUIRE( brd );
        brd->SetProject( &mgr.Prj() );
        brd->BuildListOfNets();
        brd->SynchronizeNetsAndNetClasses( false );

        FIELD_DEF   def;
        FIELD_SCENE scene;
        FIELD_EDITOR ed( def );

        ed.DropHub( brd->FindFootprintByReference( wxS( "U1" ) )->GetPosition() );
        BOOST_REQUIRE( FieldBuildScene( brd.get(), def, {}, scene ) );

        BOOST_CHECK_CLOSE( scene.m_scene.rules.clearance, 0.15, 1e-6 );

        int seen = 0;

        for( const fp::NetIn& n : scene.m_scene.nets )
        {
            if( n.name == "T2" )
            {
                BOOST_CHECK_CLOSE( n.clearance, 0.5, 1e-6 );
                seen++;
            }
            else
            {
                BOOST_CHECK_EQUAL( n.clearance, 0.0 );
            }
        }

        BOOST_CHECK_EQUAL( seen, 1 );

        // In the scene's JSON, as the core reads it
        const std::string text = fp::scene_json_text( scene.m_scene );
        BOOST_CHECK( text.find( "\"clearance\": 0.5" ) != std::string::npos
                     || text.find( "\"clearance\":0.5" ) != std::string::npos );
    }

    // Routed, with KiCad's DRC
    FIELD_DRIVE drive;
    runDrive( drive, dir, "drive.json",
              { { "board", "field_test.kicad_pcb" },
                { "steps", json::array( { { { "hub", "U1" } }, { { "route", true } },
                             { { "drc", { { "refill_zones", true } } } } } ) } } );

    const json routed = drive.Step( 1 );
    const json drc = drive.Step( 2 );

    BOOST_REQUIRE( routed["ok"].get<bool>() );
    BOOST_REQUIRE_EQUAL( routed["net_clearances"].size(), 1 );
    BOOST_CHECK_EQUAL( routed["net_clearances"][0]["net"].get<std::string>(), "T2" );
    BOOST_CHECK_CLOSE( routed["rules"]["clearance"].get<double>(), 0.15, 1e-6 );

    for( const json& l : routed["left_out"] )
        BOOST_CHECK_NE( l["net"].get<std::string>(), "T2" );

    BOOST_CHECK_EQUAL( drc["errors"].get<int>(), 0 );
    BOOST_CHECK_EQUAL( drc["by_kind"].value( "clearance", 0 ), 0 );
}


/**
 * A surface pad on the back is a terminal there: R2 flipped to B.Cu, its T2 pad goes to the
 * planner with side "B" (its part too), the report counts it, and the hub on U1 still lands T2
 * (KiCad counts it connected), with no DRC error.
 */
BOOST_AUTO_TEST_CASE( BackPadTerminal )
{
    const fs::path dir = tempOut( "back_pad" );

    // The scene
    {
        std::unique_ptr<BOARD> brd = KI_TEST::ReadBoardFromFileOrStream(
                ( dataDir() / "field_test.kicad_pcb" ).string() );
        BOOST_REQUIRE( brd );

        FOOTPRINT* r2 = brd->FindFootprintByReference( wxS( "R2" ) );
        BOOST_REQUIRE( r2 );
        r2->Flip( r2->GetPosition(), FLIP_DIRECTION::LEFT_RIGHT );
        brd->BuildConnectivity();

        FIELD_DEF    def;
        FIELD_SCENE  scene;
        FIELD_EDITOR ed( def );

        ed.DropHub( brd->FindFootprintByReference( wxS( "U1" ) )->GetPosition() );
        BOOST_REQUIRE( FieldBuildScene( brd.get(), def, {}, scene ) );

        int back = 0;

        for( const fp::PadIn& p : scene.m_scene.pads )
        {
            if( p.ref == "R2" )
            {
                BOOST_CHECK( p.back );
                back++;
            }
            else
            {
                BOOST_CHECK( !p.back );
            }
        }

        BOOST_CHECK_EQUAL( back, 2 );
        BOOST_CHECK_EQUAL( scene.m_backTerminals, 2 );
        BOOST_CHECK_EQUAL( scene.m_backPads, 0 );

        for( const fp::PartIn& pt : scene.m_scene.parts )
            BOOST_CHECK_EQUAL( pt.back, pt.ref == "R2" );

        const std::string text = fp::scene_json_text( scene.m_scene );
        BOOST_CHECK( text.find( "\"side\"" ) != std::string::npos );

        // The back pads are the core's terminals: T2 is still a signal to route
        BOOST_CHECK( std::find( scene.m_signals.begin(), scene.m_signals.end(), wxS( "T2" ) )
                     != scene.m_signals.end() );
    }

    FIELD_DRIVE drive;
    runDrive( drive, dir, "drive.json",
              { { "board", ( dataDir() / "field_test.kicad_pcb" ).string() },
                { "steps", json::array( { { { "flip_footprint", json::array( { "R2" } ) } }, { { "hub", "U1" } },
                             { { "route", true } },
                             { { "drc", { { "refill_zones", true } } } } } ) } } );

    const json routed = drive.Step( 2 );
    const json drc = drive.Step( 3 );

    BOOST_REQUIRE( routed["ok"].get<bool>() );
    BOOST_CHECK_EQUAL( routed["back_terminals"].get<int>(), 2 );

    for( const json& l : routed["left_out"] )
        BOOST_CHECK_NE( l["net"].get<std::string>(), "T2" );

    BOOST_CHECK_EQUAL( drc["errors"].get<int>(), 0 );
    BOOST_CHECK( drc["unconnected"].value( "signal", 0 ) == 0 );
}


/// kicad-cli pcb route-field on aBoard with aField: the report's JSON (aDir/aName.json), and
/// what went to stderr while it ran.
static json runCli( const fs::path& aBoard, const fs::path& aField, const fs::path& aDir,
                    const std::string& aName, double aBudget, bool aProgress,
                    std::string* aStderr = nullptr, int* aExit = nullptr )
{
    fs::create_directories( aDir );

    PCBNEW_JOBS_HANDLER                  handler( nullptr );
    std::unique_ptr<JOB_PCB_ROUTE_FIELD> job = std::make_unique<JOB_PCB_ROUTE_FIELD>();

    job->m_filename = wxPath( aBoard );
    job->m_fieldFile = wxPath( aField );
    job->m_outputBoard = wxPath( aDir / ( aName + ".kicad_pcb" ) );
    job->m_reportPath = wxPath( aDir / ( aName + ".json" ) );
    job->m_budget = aBudget;
    job->m_progress = aProgress;

    // stderr into a file while the job runs
    const fs::path errPath = aDir / ( aName + ".stderr" );
    std::fflush( stderr );
    const int saved = dup( fileno( stderr ) );
    FILE*     err = std::fopen( errPath.string().c_str(), "w" );

    dup2( fileno( err ), fileno( stderr ) );

    const int code = handler.JobRouteField( job.get() );

    std::fflush( stderr );
    dup2( saved, fileno( stderr ) );
    close( saved );
    std::fclose( err );

    if( aStderr )
        *aStderr = fileText( errPath );

    if( aExit )
        *aExit = code;

    return loadJobText( aDir / ( aName + ".json" ) );
}


/**
 * --progress: the planner's stages go to stderr as they pass, each line "progress STAGE LANDED
 * OF SECONDS", the landed never more than all and the seconds never going back; the report keeps
 * them; without --progress nothing of it is printed.
 */
BOOST_AUTO_TEST_CASE( CliProgress )
{
    const fs::path dir = tempOut( "cli_progress" );
    const fs::path board = dataDir() / "dock-mini" / "dock-mini.kicad_pcb";
    std::string    err;
    int            code = -1;

    const json report = runCli( board, dataDir() / "field_dock_hub.json", dir, "on", 0, true,
                                &err, &code );

    BOOST_REQUIRE_EQUAL( code, CLI::EXIT_CODES::SUCCESS );

    std::istringstream lines( err );
    std::string        line;
    int                n = 0;
    double             last = 0;

    while( std::getline( lines, line ) )
    {
        if( line.rfind( "progress ", 0 ) != 0 )
            continue;

        // The stage may hold spaces: the three numbers are the last three words
        std::vector<std::string> w;
        std::istringstream       words( line );

        for( std::string x; words >> x; )
            w.push_back( x );

        BOOST_REQUIRE_GE( w.size(), 5 );

        const int    landed = std::stoi( w[w.size() - 3] );
        const int    of = std::stoi( w[w.size() - 2] );
        const double secs = std::stod( w[w.size() - 1] );

        BOOST_CHECK_GE( landed, 0 );
        BOOST_CHECK_LE( landed, of );
        BOOST_CHECK_GT( of, 0 );
        BOOST_CHECK_GE( secs + 0.05, last );
        last = secs;
        n++;
    }

    BOOST_CHECK_GE( n, 1 );
    BOOST_CHECK_EQUAL( (int) report["progress"].size(), n );

    const json quiet = runCli( board, dataDir() / "field_dock_hub.json", dir, "off", 0, false,
                               &err );

    BOOST_CHECK( err.find( "progress " ) == std::string::npos );
    BOOST_CHECK( quiet["progress"].empty() );
}


/// A hub on U1 of the small board with +3V3 a rail 2 mm wide: wider than U1's pins have room
/// for, so the first round leaves it out and the maze lays it necked.
static fs::path wideRailField( const fs::path& aDir )
{
    fs::create_directories( aDir );

    const json f = { { "version", 3 },
                     { "units", "mm" },
                     { "settings", { { "rail_widths", { { "+3V3", 2.0 } } } } },
                     { "shapes", json::array( { { { "kind", "hub" }, { "id", "hub1" },
                                                  { "points", json::array( { json::array( { 20, 15 } ) } ) } } } ) } };

    std::ofstream( aDir / "wide_rail.json" ) << f.dump( 1 ) << "\n";
    return aDir / "wide_rail.json";
}


/**
 * --budget: a budget too short for anything after the first round returns the best plan so
 * far: the stages not run are named ("skipped", in the report and its summary), the plan lands
 * less than the plan without a budget (the wide rail the maze would land is left out), and what
 * it routed is on the board without a DRC error.  Without --budget nothing is skipped.
 */
BOOST_AUTO_TEST_CASE( CliBudget )
{
    const fs::path dir = tempOut( "cli_budget" );
    const fs::path board = dataDir() / "field_test.kicad_pcb";
    const fs::path field = wideRailField( dir );

    const json full = runCli( board, field, dir, "full", 0, false );
    const json part = runCli( board, field, dir, "part", 1e-4, false );

    BOOST_REQUIRE( full["ok"].get<bool>() );
    BOOST_REQUIRE( part["ok"].get<bool>() );

    BOOST_CHECK( full["summary"]["skipped"].empty() );
    BOOST_CHECK( !full["summary"]["necks"].empty() );
    BOOST_CHECK_EQUAL( full["summary"]["necks"], full["route"]["necks"] );
    BOOST_CHECK_EQUAL( full["summary"]["budget_s"].get<double>(), 0.0 );
    BOOST_CHECK_CLOSE( part["summary"]["budget_s"].get<double>(), 1e-4, 1e-6 );
    BOOST_CHECK( !part["summary"]["skipped"].empty() );
    BOOST_CHECK_EQUAL( part["summary"]["skipped"], part["route"]["skipped"] );
    BOOST_CHECK_LT( part["summary"]["connections"]["done"].get<int>(),
                    full["summary"]["connections"]["done"].get<int>() );
    BOOST_CHECK_EQUAL( full["summary"]["connections"]["done"].get<int>(),
                       full["summary"]["connections"]["of"].get<int>() );
    BOOST_CHECK_LT( part["summary"]["connections"]["done"].get<int>(),
                    part["summary"]["connections"]["of"].get<int>() );
    BOOST_CHECK_EQUAL( part["summary"]["drc_errors"].get<int>(), 0 );
}


/**
 * A rail named wider than the board has room for at its pads lands narrower where it must: the
 * plan's necks (its width, the neck's, the length) reach the report, its summary and the rails
 * listed with their widths; nothing of it is left out.
 */
BOOST_AUTO_TEST_CASE( RailNecks )
{
    const fs::path dir = tempOut( "rail_necks" );

    FIELD_DRIVE drive;
    runDrive( drive, dir, "drive.json",
              { { "board", ( dataDir() / "field_test.kicad_pcb" ).string() },
                { "settings", { { "rail_widths", { { "+3V3", 2.0 } } } } },
                { "steps", json::array( { { { "hub", "U1" } }, { { "route", true } },
                             { { "drc", { { "refill_zones", true } } } } } ) } } );

    const json routed = drive.Step( 1 );

    BOOST_REQUIRE( routed["ok"].get<bool>() );

    bool listed = false;

    for( const json& rl : routed["rail_widths"] )
    {
        if( rl["net"].get<std::string>() == "+3V3" )
        {
            BOOST_CHECK_CLOSE( rl["width"].get<double>(), 2.0, 1e-6 );
            listed = true;
        }
    }

    BOOST_CHECK( listed );
    BOOST_REQUIRE( !routed["necks"].empty() );

    for( const json& nk : routed["necks"] )
    {
        BOOST_CHECK_EQUAL( nk["net"].get<std::string>(), "+3V3" );
        BOOST_CHECK_CLOSE( nk["width"].get<double>(), 2.0, 1e-6 );
        BOOST_CHECK_LT( nk["neck"].get<double>(), 2.0 );
        BOOST_CHECK_GT( nk["neck"].get<double>(), 0.0 );
        BOOST_CHECK_GT( nk["length"].get<double>(), 0.0 );
    }

    for( const json& l : routed["left_out"] )
        BOOST_CHECK_NE( l["net"].get<std::string>(), "+3V3" );

    // Today's stack: a rail that wide is said to want a power layer (core 7553165)
    BOOST_CHECK_EQUAL( routed["stack"].get<std::string>(), "lanes-in2" );
    BOOST_CHECK( routed.value( "wide_rails", std::string() ).find( "+3V3" ) != std::string::npos );

    BOOST_CHECK_EQUAL( drive.Step( 2 )["errors"].get<int>(), 0 );
}


/// The copper zones on aBoard's aLayer: "NET#priority" each.
static std::multiset<std::string> zonesOn( const BOARD* aBoard, PCB_LAYER_ID aLayer )
{
    std::multiset<std::string> out;

    for( const ZONE* z : aBoard->Zones() )
    {
        if( !z->GetIsRuleArea() && z->IsOnLayer( aLayer ) )
            out.insert( utf8( z->GetNetname() ) + "#" + std::to_string( z->GetAssignedPriority() ) );
    }

    return out;
}


/**
 * The power planning phase (core 7553165) on Dock Mini: VBUS_C and Net-(D2-Pad2) pinned to
 * regions of the power layer (plane_nets), +5V the background.  Each region is a plane in the
 * report (kind region, its width, area and priority above the background) and becomes the
 * field's own zones on In2.Cu for its net, at that priority, beside the background's zone; the
 * pinned rails are not among the rails' connections.  Routed again, the region zones are
 * replaced, not piled up.  The routed board with the zones refilled is DRC clean, its nets all
 * connected; the reload keeps the regions as the field's.
 */
BOOST_AUTO_TEST_CASE( PowerRegionsDock )
{
    FIELD_DRIVE drive;
    BOOST_REQUIRE( drive.Run( dataDir() / "drive_dock_regions.json", tempOut( "dock_regions" ) ) );

    const json first = drive.Step( 1 );
    const json routed = drive.Step( 2 );
    const json drc = drive.Step( 3 );
    const json reload = drive.Step( 4 );

    BOOST_REQUIRE( first["ok"].get<bool>() );
    BOOST_REQUIRE( routed["ok"].get<bool>() );
    BOOST_CHECK_EQUAL( routed["power_net"].get<std::string>(), "+5V" );
    BOOST_CHECK_EQUAL( routed["plane_nets"].size(), 2 );
    BOOST_CHECK( routed["rails_as_tracks"].empty() );

    std::map<std::string, json> regions;

    for( const json& pl : routed["planes"] )
    {
        if( pl["kind"].get<std::string>() == "region" )
            regions[pl["net"].get<std::string>()] = pl;
    }

    BOOST_REQUIRE_EQUAL( regions.size(), 2 );

    for( const auto& [net, pl] : regions )
    {
        BOOST_TEST_CONTEXT( pl.dump() )
        {
            BOOST_CHECK( net == "VBUS_C" || net == "Net-(D2-Pad2)" );
            BOOST_CHECK_EQUAL( pl["layer"].get<std::string>(), "In2.Cu" );
            BOOST_CHECK_GE( pl["priority"].get<int>(), 1 );
            BOOST_CHECK_GT( pl["area_mm2"].get<double>(), 0.0 );
            BOOST_CHECK_GE( pl["outlines"].get<int>(), 1 );
        }
    }

    // Both regions reach all their pads, each one piece once poured: since the pours (core
    // e8fd116) VBUS_C is 4 of 4 (core 7553165 found no place for one pad's via by J2), nothing
    // left out
    int unjoined = 0;

    BOOST_CHECK_EQUAL( regions["Net-(D2-Pad2)"]["unjoined"].get<int>(), 0 );
    BOOST_CHECK_EQUAL( regions["VBUS_C"]["unjoined"].get<int>(), 0 );
    BOOST_CHECK_EQUAL( regions["VBUS_C"]["pads"].get<int>(), 4 );

    for( const auto& [net, pl] : regions )
    {
        unjoined += pl["unjoined"].get<int>();
        BOOST_CHECK_EQUAL( pl["pieces"].get<int>(), 1 );
    }

    BOOST_CHECK( routed["left_out"].empty() );

    // A region rail is not a rail connection (its pads are counted on its plane): no rail is
    // left to route, every signal landed, the same counts both runs
    BOOST_CHECK_EQUAL( routed["rail_of"].get<int>(), 0 );
    BOOST_CHECK_EQUAL( routed["needed"].get<int>(), first["needed"].get<int>() );
    BOOST_CHECK_EQUAL( routed["connections"].get<int>(), routed["needed"].get<int>() );

    // The zones: on In2.Cu the background's (+5V, added once, the board's) and the regions' (the
    // field's, at their priority), as many as the second run made: the first run's replaced
    const std::multiset<std::string> in2 = zonesOn( drive.Board(), In2_Cu );
    int                              regionZones = 0;

    for( const std::string& z : in2 )
    {
        BOOST_TEST_CONTEXT( z )
        {
            if( z.rfind( "+5V#", 0 ) == 0 )
                continue;

            BOOST_CHECK( z.rfind( "VBUS_C#", 0 ) == 0 || z.rfind( "Net-(D2-Pad2)#", 0 ) == 0 );
            BOOST_CHECK( z.substr( z.find( '#' ) + 1 ) != "0" );
            regionZones++;
        }
    }

    BOOST_CHECK_EQUAL( in2.count( "+5V#0" ), 1 );

    // The regions' priorities are distinct (core e8fd116: the smaller region higher), all above
    // the background's, and each region's zones carry its own
    std::set<int> priorities;

    for( const auto& [net, pl] : regions )
    {
        const int priority = pl["priority"].get<int>();

        BOOST_CHECK_GE( priority, 1 );
        BOOST_CHECK_GE( in2.count( net + "#" + std::to_string( priority ) ), 1 );
        priorities.insert( priority );
    }

    BOOST_CHECK_EQUAL( priorities.size(), regions.size() );

    if( regions.size() == 2 )
    {
        const bool vbusSmaller = regions["VBUS_C"]["area_mm2"].get<double>()
                                 < regions["Net-(D2-Pad2)"]["area_mm2"].get<double>();

        BOOST_CHECK_EQUAL( regions["VBUS_C"]["priority"].get<int>()
                                   > regions["Net-(D2-Pad2)"]["priority"].get<int>(),
                           vbusSmaller );
    }

    BOOST_CHECK_EQUAL( regionZones, (int) routed["region_zones"].size() );
    BOOST_CHECK_EQUAL( first["region_zones"].size(), routed["region_zones"].size() );
    BOOST_CHECK_EQUAL( (int) drive.Field()->Regions().size(), regionZones );
    BOOST_CHECK( routed["zones_added"].empty() );
    BOOST_CHECK_EQUAL( first["zones_added"].size(), 1 );

    // KiCad with the zones filled: no error; unconnected only what the plan says it left (the
    // region pad without a via), counted on the planes
    BOOST_CHECK_EQUAL( drc["errors"].get<int>(), 0 );
    BOOST_CHECK( drc["by_kind"].empty() );
    BOOST_CHECK_EQUAL( drc["unconnected_total"].get<int>(), unjoined );
    BOOST_CHECK_EQUAL( drc["unconnected"].value( "plane", 0 ), unjoined );

    // Reloaded: the same field and copper, the regions still the field's
    BOOST_CHECK( reload["same_description"].get<bool>() );
    BOOST_CHECK( reload["same_copper"].get<bool>() );
    BOOST_CHECK( !reload["needs_replan"].get<bool>() );
    BOOST_CHECK_EQUAL( reload["members"].get<int>(), (int) drive.Field()->GetItems().size() );
}


/**
 * The planning phase's own rule on G474: VBUS made 2 mm wide (at least four lane pitches) gets a
 * region of the power layer without being named, its zone the field's above the +3V3 background;
 * DRC is clean with the zones filled.  Pinned to tracks (track_nets) it gets none and stays a
 * rail at its width.
 */
BOOST_AUTO_TEST_CASE( PowerRegionPins )
{
    FIELD_DRIVE drive;
    BOOST_REQUIRE( drive.Run( dataDir() / "drive_g474_regions.json", tempOut( "g474_regions" ) ) );

    const json routed = drive.Step( 1 );
    const json drc = drive.Step( 2 );
    int        vbus = 0;

    BOOST_REQUIRE( routed["ok"].get<bool>() );
    BOOST_CHECK_EQUAL( routed["power_net"].get<std::string>(), "+3V3" );

    for( const json& pl : routed["planes"] )
    {
        if( pl["kind"].get<std::string>() == "region" )
        {
            BOOST_CHECK_EQUAL( pl["net"].get<std::string>(), "VBUS" );
            BOOST_CHECK_CLOSE( pl["width"].get<double>(), 2.0, 1e-6 );
            vbus++;
        }
    }

    BOOST_CHECK_EQUAL( vbus, 1 );
    BOOST_CHECK( zonesOn( drive.Board(), In2_Cu ).count( "VBUS#1" ) >= 1 );
    BOOST_CHECK_GE( drive.Field()->Regions().size(), 1 );
    BOOST_CHECK_EQUAL( drc["errors"].get<int>(), 0 );

    // Since the pours (core e8fd116) VBUS's region is one piece once KiCad fills it, as the core's
    // self-check says: nothing unconnected on the planes
    BOOST_CHECK_EQUAL( drc["unconnected"].value( "plane", 0 ), 0 );

    for( const json& pl : routed["planes"] )
    {
        if( pl["layer"].get<std::string>() == "In2.Cu" )
            BOOST_CHECK_EQUAL( pl.value( "pieces", 0 ), 1 );
    }

    FIELD_DRIVE pinned;
    BOOST_REQUIRE( pinned.Run( dataDir() / "drive_g474_track_pin.json", tempOut( "g474_track_pin" ) ) );

    const json tracked = pinned.Step( 1 );

    BOOST_REQUIRE( tracked["ok"].get<bool>() );
    BOOST_CHECK_EQUAL( tracked["track_nets"].size(), 1 );

    for( const json& pl : tracked["planes"] )
        BOOST_CHECK_NE( pl["kind"].get<std::string>(), "region" );

    BOOST_CHECK( pinned.Field()->Regions().empty() );
    BOOST_CHECK_EQUAL( zonesOn( pinned.Board(), In2_Cu ).count( "VBUS#1" ), 0 );
}


/**
 * kicad-cli pcb route-field --plane-nets Net-(D2-Pad2) on Dock Mini: the region in the report (each plane's kind, area,
 * outlines; the summary's region zone count) and the printed lines, their zones in the output
 * board; with the zones filled the routed board is DRC clean through the command, nothing
 * unconnected.  On today's
 * stack a wide rail is said to want a power layer.
 */
BOOST_AUTO_TEST_CASE( CliPowerRegions )
{
    const fs::path out = tempOut( "cli_regions" );
    const fs::path board = dataDir() / "dock-mini" / "dock-mini.kicad_pcb";

    fs::create_directories( out );

    auto run = [&]( const char* aName, const char* aStack, const char* aPlanes )
               {
                   PCBNEW_JOBS_HANDLER                  handler( nullptr );
                   std::unique_ptr<JOB_PCB_ROUTE_FIELD> job = std::make_unique<JOB_PCB_ROUTE_FIELD>();

                   job->m_filename = wxPath( board );
                   job->m_fieldFile = wxPath( dataDir() / "field_dock_hub.json" );
                   job->m_outputBoard = wxPath( out / ( std::string( aName ) + ".kicad_pcb" ) );
                   job->m_reportPath = wxPath( out / ( std::string( aName ) + ".json" ) );
                   job->m_stack = wxString::FromUTF8( aStack );
                   job->m_planeNets = wxString::FromUTF8( aPlanes );
                   return handler.JobRouteField( job.get() );
               };

    BOOST_REQUIRE_EQUAL( run( "regions", "power-plane", "Net-(D2-Pad2)" ),
                         CLI::EXIT_CODES::SUCCESS );

    const json  rep = loadJobText( out / "regions.json" );
    const json& sum = rep["summary"];
    int         regions = 0;

    for( const json& pl : sum["planes"] )
    {
        BOOST_CHECK_EQUAL( pl["done"].get<int>(), pl["of"].get<int>() );

        if( pl["kind"].get<std::string>() == "region" )
        {
            BOOST_CHECK_GT( pl["area_mm2"].get<double>(), 0.0 );
            regions++;
        }
    }

    BOOST_CHECK_EQUAL( regions, 1 );
    BOOST_CHECK_GE( sum["region_zones"].get<int>(), 1 );
    BOOST_CHECK_EQUAL( sum["drc_errors"].get<int>(), 0 );
    BOOST_CHECK( sum["unconnected"].empty() );
    BOOST_CHECK_EQUAL( sum["left_out"].get<int>(), 0 );

    std::unique_ptr<BOARD> b = KI_TEST::ReadBoardFromFileOrStream(
            ( out / "regions.kicad_pcb" ).string() );
    BOOST_REQUIRE( b );

    const std::multiset<std::string> in2 = zonesOn( b.get(), In2_Cu );
    int                              d2 = 0;

    for( const std::string& z : in2 )
        d2 += z.rfind( "Net-(D2-Pad2)#", 0 ) == 0 ? 1 : 0;

    BOOST_CHECK_GE( d2, 1 );
    BOOST_CHECK_EQUAL( in2.count( "+5V#0" ), 1 );

    // Today's stack: no region, and no rail wide enough to want a power layer
    BOOST_REQUIRE_EQUAL( run( "lanes", "lanes-in2", "" ), CLI::EXIT_CODES::SUCCESS );

    const json lanes = loadJobText( out / "lanes.json" );

    BOOST_CHECK_EQUAL( lanes["summary"]["region_zones"].get<int>(), 0 );
    BOOST_CHECK( lanes["summary"]["wide_rails"].get<std::string>().empty() );
}


/**
 * The power layer's pour settings (core e8fd116): plane_grow (3 mm; below 0 fills), plane_neck
 * (0.3) and plane_min_width (0.2), and (core 6093742) plane_background_width (1), plane_bridge
 * (0.4), plane_sliver (1) and plane_close (4; 0 off), and (core 6fa69e4) plane_antipad_gap (0: off) are
 * the core's defaults, round-trip through the field's description (fill as -1) and reach the scene's
 * options and key.
 */
BOOST_AUTO_TEST_CASE( PlaneGrowRoundTrip )
{
    const FIELD_SETTINGS dflt;

    BOOST_CHECK_CLOSE( dflt.m_planeGrow, fp::Options().plane_grow, 1e-9 );
    BOOST_CHECK_CLOSE( dflt.m_planeNeck, fp::Options().plane_neck, 1e-9 );
    BOOST_CHECK_CLOSE( dflt.m_planeMinWidth, fp::Options().plane_min_width, 1e-9 );
    BOOST_CHECK_CLOSE( dflt.m_planeBackgroundWidth, fp::Options().plane_background_width, 1e-9 );
    BOOST_CHECK_CLOSE( dflt.m_planeBridge, fp::Options().plane_bridge, 1e-9 );
    BOOST_CHECK_CLOSE( dflt.m_planeSliver, fp::Options().plane_sliver, 1e-9 );
    BOOST_CHECK_CLOSE( dflt.m_planeClose, fp::Options().plane_close, 1e-9 );
    BOOST_CHECK_EQUAL( dflt.m_planeAntipadGap, fp::Options().plane_antipad_gap );
    BOOST_CHECK_EQUAL( dflt.m_planeAntipadGap, 0.0 );

    for( double grow : { -1.0, 0.0, 1.25, 3.0, 6.0 } )
    {
        BOOST_TEST_CONTEXT( grow )
        {
            FIELD_DEF def;
            def.m_settings.m_planeGrow = grow;
            def.m_settings.m_planeNeck = 0.25;
            def.m_settings.m_planeMinWidth = 0.15;
            def.m_settings.m_planeBackgroundWidth = 1.5;
            def.m_settings.m_planeBridge = 0.3;
            def.m_settings.m_planeSliver = 0.0;
            def.m_settings.m_planeClose = grow < 0 ? 0.0 : 2.5;
            def.m_settings.m_planeAntipadGap = grow < 0 ? 0.0 : 0.22;

            FIELD_DEF back;
            BOOST_REQUIRE( back.FromJson( def.ToJson() ) );
            BOOST_CHECK( back.m_settings == def.m_settings );
            BOOST_CHECK_CLOSE( back.m_settings.m_planeGrow + 10, grow + 10, 1e-9 );
        }
    }

    // An old save without them: the defaults
    FIELD_DEF old;
    BOOST_REQUIRE( old.FromJson( R"({"version":3,"shapes":[],"settings":{"rounds":4}})" ) );
    BOOST_CHECK_CLOSE( old.m_settings.m_planeGrow, 3.0, 1e-9 );
    BOOST_CHECK_CLOSE( old.m_settings.m_planeNeck, 0.3, 1e-9 );
    BOOST_CHECK_CLOSE( old.m_settings.m_planeMinWidth, 0.2, 1e-9 );
    BOOST_CHECK_CLOSE( old.m_settings.m_planeBackgroundWidth, 1.0, 1e-9 );
    BOOST_CHECK_CLOSE( old.m_settings.m_planeBridge, 0.4, 1e-9 );
    BOOST_CHECK_CLOSE( old.m_settings.m_planeSliver, 1.0, 1e-9 );
    BOOST_CHECK_CLOSE( old.m_settings.m_planeClose, 4.0, 1e-9 );
    BOOST_CHECK_EQUAL( old.m_settings.m_planeAntipadGap, 0.0 );

    // The scene the planner gets
    std::unique_ptr<BOARD> g474 = KI_TEST::ReadBoardFromFileOrStream(
            ( dataDir() / "g474" / "g474.kicad_pcb" ).string() );
    BOOST_REQUIRE( g474 );

    FIELD_DEF def;
    def.m_settings.m_stack = FIELD_STACK_POWER;
    def.m_settings.m_planeGrow = -1.0;
    def.m_settings.m_planeNeck = 0.35;
    def.m_settings.m_planeMinWidth = 0.25;
    def.m_settings.m_planeBackgroundWidth = 1.2;
    def.m_settings.m_planeBridge = 0.45;
    def.m_settings.m_planeSliver = 0.8;
    def.m_settings.m_planeClose = 0.0;
    def.m_settings.m_planeAntipadGap = 0.22;

    FIELD_SHAPE hub;
    hub.m_id = wxS( "hub1" );
    hub.m_points.push_back( g474->FindFootprintByReference( wxS( "U1" ) )->GetPosition() );
    def.m_shapes.push_back( hub );

    FIELD_SCENE scene;
    const bool  built = FieldBuildScene( g474.get(), def, {}, scene );
    BOOST_TEST_INFO( utf8( scene.m_why ) );
    BOOST_REQUIRE( built );
    BOOST_CHECK_CLOSE( scene.m_scene.opt.plane_grow, -1.0, 1e-9 );
    BOOST_CHECK_CLOSE( scene.m_scene.opt.plane_neck, 0.35, 1e-9 );
    BOOST_CHECK_CLOSE( scene.m_scene.opt.plane_min_width, 0.25, 1e-9 );
    BOOST_CHECK_CLOSE( scene.m_scene.opt.plane_background_width, 1.2, 1e-9 );
    BOOST_CHECK_CLOSE( scene.m_scene.opt.plane_bridge, 0.45, 1e-9 );
    BOOST_CHECK_CLOSE( scene.m_scene.opt.plane_sliver, 0.8, 1e-9 );
    BOOST_CHECK_EQUAL( scene.m_scene.opt.plane_close, 0.0 );
    BOOST_CHECK_CLOSE( scene.m_scene.opt.plane_antipad_gap, 0.22, 1e-9 );

    // Each changes the scene key (a cached plan is not reused across them)
    FIELD_DEF other = def;
    other.m_settings.m_planeClose = 4.0;

    FIELD_SCENE scene2;
    BOOST_REQUIRE( FieldBuildScene( g474.get(), other, {}, scene2 ) );
    BOOST_CHECK( scene2.m_key != scene.m_key );

    FIELD_DEF gapOff = def;
    gapOff.m_settings.m_planeAntipadGap = 0.0;

    FIELD_SCENE scene3;
    BOOST_REQUIRE( FieldBuildScene( g474.get(), gapOff, {}, scene3 ) );
    BOOST_CHECK_EQUAL( scene3.m_scene.opt.plane_antipad_gap, 0.0 );
    BOOST_CHECK( scene3.m_key != scene.m_key );

    // The scene file carries it (the core's scene_to_json / scene_from_json)
    BOOST_CHECK_CLOSE( fp::scene_from_json( fp::scene_to_json( scene.m_scene ) ).opt.plane_antipad_gap,
                       0.22, 1e-9 );
}


/**
 * The board's minimum connection width (core 42cb336: Options::min_connection_width, 0 unknown)
 * reaches the scene from the board's design settings (KiCad's DRC connection_width check), changes
 * the scene key and round-trips through the scene file.
 */
BOOST_AUTO_TEST_CASE( MinConnectionWidth )
{
    BOOST_CHECK_EQUAL( fp::Options().min_connection_width, 0.0 );

    std::unique_ptr<BOARD> g474 = KI_TEST::ReadBoardFromFileOrStream(
            ( dataDir() / "g474" / "g474.kicad_pcb" ).string() );
    BOOST_REQUIRE( g474 );

    FIELD_DEF def;
    def.m_settings.m_stack = FIELD_STACK_POWER;

    FIELD_SHAPE hub;
    hub.m_id = wxS( "hub1" );
    hub.m_points.push_back( g474->FindFootprintByReference( wxS( "U1" ) )->GetPosition() );
    def.m_shapes.push_back( hub );

    // As the board has it
    FIELD_SCENE asIs;
    BOOST_REQUIRE( FieldBuildScene( g474.get(), def, {}, asIs ) );
    BOOST_CHECK_CLOSE( asIs.m_scene.opt.min_connection_width + 1,
                       pcbIUScale.IUTomm( g474->GetDesignSettings().m_MinConn ) + 1, 1e-9 );

    // 0.127 mm (5 mil), then none
    g474->GetDesignSettings().m_MinConn = pcbIUScale.mmToIU( 0.127 );

    FIELD_SCENE scene;
    BOOST_REQUIRE( FieldBuildScene( g474.get(), def, {}, scene ) );
    BOOST_CHECK_CLOSE( scene.m_scene.opt.min_connection_width, 0.127, 1e-6 );
    BOOST_CHECK_CLOSE( fp::scene_from_json( fp::scene_to_json( scene.m_scene ) )
                               .opt.min_connection_width,
                       0.127, 1e-6 );

    g474->GetDesignSettings().m_MinConn = 0;

    FIELD_SCENE none;
    BOOST_REQUIRE( FieldBuildScene( g474.get(), def, {}, none ) );
    BOOST_CHECK_EQUAL( none.m_scene.opt.min_connection_width, 0.0 );
    BOOST_CHECK( none.m_key != scene.m_key );
}


/**
 * A region's holes (core 6093742: PlaneOut::holes, one list per outline): each outline is a zone,
 * and its holes are holes of that zone's outline, so the background they hold is not poured
 * over.  A plane of two outlines with a hole only in the second: two zones, the first whole.
 */
BOOST_AUTO_TEST_CASE( RegionZoneHoles )
{
    std::unique_ptr<BOARD> g474 = KI_TEST::ReadBoardFromFileOrStream(
            ( dataDir() / "g474" / "g474.kicad_pcb" ).string() );
    BOOST_REQUIRE( g474 );

    const BOX2I  box = g474->GetBoardEdgesBoundingBox();
    const double cx = pcbIUScale.IUTomm( box.GetCenter().x );
    const double cy = pcbIUScale.IUTomm( box.GetCenter().y );

    auto square = [&]( double aX, double aY, double aHalf, bool aCcw )
                  {
                      std::vector<fp::V> s = { fp::V( aX - aHalf, aY - aHalf ),
                                               fp::V( aX + aHalf, aY - aHalf ),
                                               fp::V( aX + aHalf, aY + aHalf ),
                                               fp::V( aX - aHalf, aY + aHalf ) };

                      if( !aCcw )
                          std::reverse( s.begin(), s.end() );

                      return s;
                  };

    fp::Plan      plan;
    fp::PlaneOut  pl;
    pl.net = "VBUS";
    pl.layer = "In2.Cu";
    pl.priority = 1;
    pl.min_width = 0.2;
    pl.outline = { square( cx - 6, cy, 2, true ), square( cx + 6, cy, 5, true ) };
    pl.holes = { {}, { square( cx + 6, cy, 1, false ), square( cx + 8, cy + 3, 0.5, false ) } };
    plan.planes.push_back( pl );

    std::vector<ZONE*> zones = FieldRegionZones( plan, g474.get() );
    BOOST_REQUIRE_EQUAL( zones.size(), 2u );

    const double mm = pcbIUScale.mmToIU( 1.0 );
    const double iu2 = mm * mm;

    BOOST_CHECK_EQUAL( zones[0]->Outline()->OutlineCount(), 1 );
    BOOST_CHECK_EQUAL( zones[0]->Outline()->HoleCount( 0 ), 0 );
    BOOST_CHECK_CLOSE( std::fabs( zones[0]->Outline()->Area() ) / iu2, 16.0, 0.01 );

    BOOST_CHECK_EQUAL( zones[1]->Outline()->OutlineCount(), 1 );
    BOOST_REQUIRE_EQUAL( zones[1]->Outline()->HoleCount( 0 ), 2 );
    BOOST_CHECK_EQUAL( zones[1]->Outline()->CHole( 0, 0 ).PointCount(), 4 );
    BOOST_CHECK_EQUAL( zones[1]->Outline()->CHole( 0, 1 ).PointCount(), 4 );
    BOOST_CHECK( !zones[1]->Outline()->Contains( VECTOR2I( pcbIUScale.mmToIU( cx + 6 ),
                                                           pcbIUScale.mmToIU( cy ) ) ) );
    BOOST_CHECK( zones[1]->Outline()->Contains( VECTOR2I( pcbIUScale.mmToIU( cx + 9 ),
                                                          pcbIUScale.mmToIU( cy - 3 ) ) ) );
    BOOST_CHECK_CLOSE( std::fabs( zones[1]->Outline()->Area() ) / iu2, 100.0 - 4.0 - 1.0, 0.01 );

    for( ZONE* z : zones )
        delete z;
}


/**
 * A region's outlines as core 42cb336 hands them out: a plug across an outline is a notch in it
 * (an outline loop not convex, and a region of more loops), and holes[k], parallel to outline[k],
 * never overlap.  One zone per loop, with its own holes and only those; a notched loop's notch is
 * not poured.  The plugin's own hole union stays as a safety net: two holes that overlap anyway
 * (a plan from an older core) are still one hole of the zone.
 */
BOOST_AUTO_TEST_CASE( RegionZoneNotches )
{
    std::unique_ptr<BOARD> g474 = KI_TEST::ReadBoardFromFileOrStream(
            ( dataDir() / "g474" / "g474.kicad_pcb" ).string() );
    BOOST_REQUIRE( g474 );

    const BOX2I  box = g474->GetBoardEdgesBoundingBox();
    const double cx = pcbIUScale.IUTomm( box.GetCenter().x );
    const double cy = pcbIUScale.IUTomm( box.GetCenter().y );

    auto rect = [&]( double aX0, double aY0, double aX1, double aY1, bool aCcw )
                {
                    std::vector<fp::V> s = { fp::V( aX0, aY0 ), fp::V( aX1, aY0 ),
                                             fp::V( aX1, aY1 ), fp::V( aX0, aY1 ) };

                    if( !aCcw )
                        std::reverse( s.begin(), s.end() );

                    return s;
                };

    // Loop 0: a 6 x 6 square notched 1 x 2 from its top edge (a plug across it): 36 - 2 = 34 mm2.
    // Loop 1: a 4 x 4 square with two holes apart.  Loop 2: a 3 x 3 square, no holes.
    const double x0 = cx - 10, y0 = cy - 3;
    std::vector<fp::V> notched = { fp::V( x0, y0 ), fp::V( x0 + 2.5, y0 ), fp::V( x0 + 2.5, y0 + 2 ),
                                   fp::V( x0 + 3.5, y0 + 2 ), fp::V( x0 + 3.5, y0 ),
                                   fp::V( x0 + 6, y0 ), fp::V( x0 + 6, y0 + 6 ),
                                   fp::V( x0, y0 + 6 ) };

    fp::Plan     plan;
    fp::PlaneOut pl;
    pl.net = "VBUS";
    pl.layer = "In2.Cu";
    pl.priority = 1;
    pl.min_width = 0.2;
    pl.outline = { notched, rect( cx, cy - 2, cx + 4, cy + 2, true ),
                   rect( cx + 8, cy - 1.5, cx + 11, cy + 1.5, true ) };
    pl.holes = { {},
                 { rect( cx + 0.5, cy - 1.5, cx + 1.5, cy - 0.5, false ),
                   rect( cx + 2.5, cy + 0.5, cx + 3.5, cy + 1.5, false ) },
                 {} };
    plan.planes.push_back( pl );

    const double mm = pcbIUScale.mmToIU( 1.0 );
    const double iu2 = mm * mm;
    auto at = [&]( double aX, double aY )
              {
                  return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
              };

    std::vector<ZONE*> zones = FieldRegionZones( plan, g474.get() );
    BOOST_REQUIRE_EQUAL( zones.size(), 3u );

    // The notched loop: one outline, no holes, the notch not poured
    BOOST_CHECK_EQUAL( zones[0]->Outline()->OutlineCount(), 1 );
    BOOST_CHECK_EQUAL( zones[0]->Outline()->HoleCount( 0 ), 0 );
    BOOST_CHECK_CLOSE( std::fabs( zones[0]->Outline()->Area() ) / iu2, 34.0, 0.01 );
    BOOST_CHECK( !zones[0]->Outline()->Contains( at( x0 + 3, y0 + 1 ) ) );
    BOOST_CHECK( zones[0]->Outline()->Contains( at( x0 + 3, y0 + 3 ) ) );

    // The second: its two holes on it
    BOOST_CHECK_EQUAL( zones[1]->Outline()->OutlineCount(), 1 );
    BOOST_CHECK_EQUAL( zones[1]->Outline()->HoleCount( 0 ), 2 );
    BOOST_CHECK_CLOSE( std::fabs( zones[1]->Outline()->Area() ) / iu2, 16.0 - 2.0, 0.01 );
    BOOST_CHECK( !zones[1]->Outline()->Contains( at( cx + 1, cy - 1 ) ) );

    // The third whole
    BOOST_CHECK_EQUAL( zones[2]->Outline()->HoleCount( 0 ), 0 );
    BOOST_CHECK_CLOSE( std::fabs( zones[2]->Outline()->Area() ) / iu2, 9.0, 0.01 );

    for( ZONE* z : zones )
    {
        BOOST_CHECK_EQUAL( z->GetLayer(), g474->GetLayerID( wxS( "In2.Cu" ) ) );
        delete z;
    }

    // The safety net: the second loop's holes overlapping (1 x 1 and 1 x 1 sharing 0.5 x 1):
    // one hole of 1.5 mm2
    plan.planes[0].holes[1] = { rect( cx + 0.5, cy - 0.5, cx + 1.5, cy + 0.5, false ),
                                rect( cx + 1.0, cy - 0.5, cx + 2.0, cy + 0.5, false ) };
    zones = FieldRegionZones( plan, g474.get() );
    BOOST_REQUIRE_EQUAL( zones.size(), 3u );
    BOOST_CHECK_EQUAL( zones[1]->Outline()->OutlineCount(), 1 );
    BOOST_CHECK_EQUAL( zones[1]->Outline()->HoleCount( 0 ), 1 );
    BOOST_CHECK_CLOSE( std::fabs( zones[1]->Outline()->Area() ) / iu2, 16.0 - 1.5, 0.01 );

    for( ZONE* z : zones )
        delete z;
}


static const json* planeOf( const json& aRouted, const std::string& aNet );


/**
 * The background's plugs (core 6fa69e4: the background, which has no outline, carries holes[0], bars
 * between antipads closer than the least width): holes of the whole-layer zone, as braid-field's
 * emit_plan writes them.  Plugs that overlap (three antipads close together) are merged into one
 * hole: KiCad fills a zone with overlapping holes wrongly.
 */
BOOST_AUTO_TEST_CASE( BackgroundZoneHoles )
{
    std::unique_ptr<BOARD> g474 = KI_TEST::ReadBoardFromFileOrStream(
            ( dataDir() / "g474" / "g474.kicad_pcb" ).string() );
    BOOST_REQUIRE( g474 );

    const BOX2I  box = g474->GetBoardEdgesBoundingBox();
    const double cx = pcbIUScale.IUTomm( box.GetCenter().x );
    const double cy = pcbIUScale.IUTomm( box.GetCenter().y );

    auto bar = [&]( double aX, double aY )
               {
                   return std::vector<fp::V>{ fp::V( aX + 0.4, aY + 0.05 ), fp::V( aX - 0.4, aY + 0.05 ),
                                              fp::V( aX - 0.4, aY - 0.05 ), fp::V( aX + 0.4, aY - 0.05 ) };
               };

    fp::Plan     plan;
    fp::PlaneOut bg;
    bg.net = "VBUS";
    bg.layer = "In2.Cu";
    bg.min_width = 0.2;
    bg.pieces = 1;
    std::vector<fp::V> across = bar( cx, cy );     // the first bar turned a right angle: a cross

    for( fp::V& q : across )
        q = fp::V( cx - ( q.y - cy ), cy + ( q.x - cx ) );

    bg.holes = { { bar( cx, cy ), bar( cx + 5, cy - 2 ), across } };
    plan.planes.push_back( bg );

    std::vector<ZONE*> zones = FieldPlaneZones( plan, g474.get(), 0.2 );
    BOOST_REQUIRE_EQUAL( zones.size(), 1u );

    const SHAPE_POLY_SET& o = *zones[0]->Outline();
    BOOST_CHECK_EQUAL( o.OutlineCount(), 1 );
    BOOST_REQUIRE_EQUAL( o.HoleCount( 0 ), 2 );
    BOOST_CHECK( !o.Contains( VECTOR2I( pcbIUScale.mmToIU( cx ), pcbIUScale.mmToIU( cy ) ) ) );
    BOOST_CHECK( !o.Contains( VECTOR2I( pcbIUScale.mmToIU( cx ), pcbIUScale.mmToIU( cy + 0.3 ) ) ) );
    BOOST_CHECK( !o.Contains( VECTOR2I( pcbIUScale.mmToIU( cx + 5 ), pcbIUScale.mmToIU( cy - 2 ) ) ) );
    BOOST_CHECK( o.Contains( VECTOR2I( pcbIUScale.mmToIU( cx ), pcbIUScale.mmToIU( cy + 1 ) ) ) );
    BOOST_CHECK_EQUAL( zones[0]->GetMinThickness(), pcbIUScale.mmToIU( 0.2 ) );

    for( ZONE* z : zones )
        delete z;

    // No plugs: the zone is the board's box, no holes
    plan.planes[0].holes.clear();
    zones = FieldPlaneZones( plan, g474.get(), 0.2 );
    BOOST_REQUIRE_EQUAL( zones.size(), 1u );
    BOOST_CHECK_EQUAL( zones[0]->Outline()->HoleCount( 0 ), 0 );

    for( ZONE* z : zones )
        delete z;
}


/**
 * The self-check's necks (core 6fa69e4: PlaneOut::necks, each a "plane neck" problem; core 42cb336:
 * under the board's minimum connection width) and thin places (core 42cb336: PlaneOut::thin, from
 * that minimum up to the zone's least width, which KiCad passes) reach the meters' planes and the
 * route report's planes[].necks and planes[].thin ({at, width}); the background's plugs its
 * planes[].holes.  A plane without them has no "necks" or "thin" key.  --strict fails on necks,
 * not on thin places.
 */
BOOST_AUTO_TEST_CASE( PlaneNecksReport )
{
    std::unique_ptr<BOARD> g474 = KI_TEST::ReadBoardFromFileOrStream(
            ( dataDir() / "g474" / "g474.kicad_pcb" ).string() );
    BOOST_REQUIRE( g474 );

    FIELD_DEF def;
    def.m_settings.m_stack = FIELD_STACK_POWER;

    FIELD_SHAPE hub;
    hub.m_id = wxS( "hub1" );
    hub.m_points.push_back( g474->FindFootprintByReference( wxS( "U1" ) )->GetPosition() );
    def.m_shapes.push_back( hub );

    FIELD_SCENE scene;
    BOOST_REQUIRE( FieldBuildScene( g474.get(), def, {}, scene ) );
    BOOST_REQUIRE( !scene.m_scene.power_layer.empty() );

    FIELD_RESULT res;
    fp::PlaneOut bg;
    bg.net = "VBUS";
    bg.layer = scene.m_scene.power_layer;
    bg.pads = 4;
    bg.pieces = 1;
    bg.min_width = 0.2;
    bg.holes = { { { fp::V( 10, 10 ), fp::V( 11, 10 ), fp::V( 11, 10.1 ), fp::V( 10, 10.1 ) } } };
    bg.necks = { { fp::V( 12.5, 20.25 ), 0.11 }, { fp::V( 30, 5 ), 0.105 } };
    bg.thin = { { fp::V( 7, 8 ), 0.169 }, { fp::V( 9, 4.5 ), 0.149 }, { fp::V( 2, 2 ), 0.16 } };
    res.m_plan.planes.push_back( bg );

    fp::PlaneOut region;
    region.net = "+3V3";
    region.layer = scene.m_scene.power_layer;
    region.outline = { { fp::V( 0, 0 ), fp::V( 5, 0 ), fp::V( 5, 5 ), fp::V( 0, 5 ) } };
    region.priority = 1;
    region.pads = 2;
    region.pieces = 1;
    region.min_width = 0.2;
    res.m_plan.planes.push_back( region );

    for( const fp::PlaneOut& pl : res.m_plan.planes )
    {
        for( const auto& [at, w] : pl.necks )
        {
            fp::Problem p;
            p.kind = "plane neck";
            p.at = at;
            p.what = pl.net + "'s pour is narrow here";
            res.m_plan.problems.push_back( p );
        }
    }

    const FIELD_METERS m = FieldMeters( res.m_plan, scene, g474.get() );

    const FIELD_METERS::PLANE* vbus = nullptr;

    for( const FIELD_METERS::PLANE& pl : m.m_planes )
    {
        if( pl.m_net == wxS( "VBUS" ) )
            vbus = &pl;
    }

    BOOST_REQUIRE( vbus );
    BOOST_REQUIRE_EQUAL( vbus->m_necks.size(), 2u );
    BOOST_CHECK_CLOSE( vbus->m_necks[1].second, 0.105, 1e-9 );
    BOOST_REQUIRE_EQUAL( vbus->m_thin.size(), 3u );
    BOOST_CHECK_CLOSE( vbus->m_thin[1].second, 0.149, 1e-9 );
    BOOST_CHECK_CLOSE( vbus->m_thin[1].first.y, 4.5, 1e-9 );
    BOOST_CHECK_EQUAL( vbus->m_holes, 1 );
    BOOST_CHECK_EQUAL( vbus->m_area, 0.0 );

    const json r = FieldRouteJson( scene, res, m, 0 );

    const json* jb = planeOf( r, "VBUS" );
    BOOST_REQUIRE( jb );
    BOOST_REQUIRE( jb->contains( "necks" ) );
    BOOST_REQUIRE_EQUAL( ( *jb )["necks"].size(), 2u );
    BOOST_CHECK_CLOSE( ( *jb )["necks"][0]["width"].get<double>(), 0.11, 1e-9 );
    BOOST_CHECK_CLOSE( ( *jb )["necks"][0]["at"][0].get<double>(), 12.5, 1e-9 );
    BOOST_CHECK_CLOSE( ( *jb )["necks"][0]["at"][1].get<double>(), 20.25, 1e-9 );
    BOOST_CHECK_EQUAL( ( *jb )["holes"].get<int>(), 1 );
    BOOST_REQUIRE( jb->contains( "thin" ) );
    BOOST_REQUIRE_EQUAL( ( *jb )["thin"].size(), 3u );
    BOOST_CHECK_CLOSE( ( *jb )["thin"][0]["width"].get<double>(), 0.169, 1e-9 );
    BOOST_CHECK_CLOSE( ( *jb )["thin"][0]["at"][0].get<double>(), 7.0, 1e-9 );

    const json* jr = planeOf( r, "+3V3" );
    BOOST_REQUIRE( jr );
    BOOST_CHECK( !jr->contains( "necks" ) );
    BOOST_CHECK( !jr->contains( "thin" ) );

    // --strict: the necks fail, one reason for VBUS; thin places alone do not
    const std::vector<std::string> strict = FieldStrictPlanes( r["planes"] );
    BOOST_REQUIRE_EQUAL( strict.size(), 1u );
    BOOST_CHECK( strict[0].find( "VBUS" ) == 0 );
    BOOST_CHECK( strict[0].find( "2 necks" ) != std::string::npos );

    json thinOnly = r["planes"];

    for( json& pl : thinOnly )
        pl.erase( "necks" );

    BOOST_CHECK( FieldStrictPlanes( thinOnly ).empty() );

    int neckProblems = 0;

    for( const json& p : r["problems"] )
        neckProblems += p.value( "kind", std::string() ) == "plane neck";

    BOOST_CHECK_EQUAL( neckProblems, 2 );
}


/// G474 with VBUS 2 mm wide on the power stack (a region by the rule), aSettings added, routed
/// with the zones refilled: the route step and the DRC step.
static std::pair<json, json> g474Regions( const std::string& aName, const json& aSettings,
                                          FIELD_DRIVE& aDrive )
{
    json settings = { { "stack", "power-plane" }, { "rail_widths", { { "VBUS", 2.0 } } } };

    for( const auto& [k, v] : aSettings.items() )
        settings[k] = v;

    runDrive( aDrive, tempOut( aName ), "job.json",
              { { "board", ( dataDir() / "g474" / "g474.kicad_pcb" ).string() },
                { "out_board", "out.kicad_pcb" },
                { "settings", settings },
                { "steps", json::array( { { { "hub", "U1" } }, { { "route", true } },
                                          { { "drc", { { "refill_zones", true } } } } } ) } } );

    return { aDrive.Step( 1 ), aDrive.Step( 2 ) };
}


static const json* planeOf( const json& aRouted, const std::string& aNet )
{
    for( const json& pl : aRouted["planes"] )
    {
        if( pl["net"].get<std::string>() == aNet )
            return &pl;
    }

    return nullptr;
}


/**
 * plane_grow changes the pour: VBUS's region on G474 grown 1 mm is smaller than at the default
 * 3 mm, and filled (below 0) at least as large.  Each is in one piece by the core's self-check,
 * and the region zones are made as the check filled them: least width plane_min_width, solid
 * pads, the scene's clearance.
 */
BOOST_AUTO_TEST_CASE( PlaneGrowArea )
{
    std::map<std::string, double> area;

    for( const auto& [name, grow] : std::vector<std::pair<std::string, double>>{ { "grow1", 1.0 },
                                                                                { "grow3", 3.0 },
                                                                                { "fill", -1.0 } } )
    {
        BOOST_TEST_CONTEXT( name )
        {
            FIELD_DRIVE drive;
            const auto [routed, drc] = g474Regions( "g474_" + name,
                                                    { { "plane_grow", grow },
                                                      { "plane_min_width", 0.25 } },
                                                    drive );

            BOOST_REQUIRE( routed["ok"].get<bool>() );

            const json* vbus = planeOf( routed, "VBUS" );
            BOOST_REQUIRE( vbus );
            BOOST_CHECK_EQUAL( ( *vbus )["kind"].get<std::string>(), "region" );
            BOOST_CHECK_EQUAL( ( *vbus )["pieces"].get<int>(), 1 );
            BOOST_CHECK_CLOSE( ( *vbus )["min_width"].get<double>(), 0.25, 1e-9 );
            area[name] = ( *vbus )["area_mm2"].get<double>();

            for( const BOARD_ITEM* item : drive.Field()->Regions() )
            {
                const ZONE* zone = static_cast<const ZONE*>( item );

                BOOST_CHECK_EQUAL( zone->GetMinThickness(), pcbIUScale.mmToIU( 0.25 ) );
                BOOST_CHECK( zone->GetPadConnection() == ZONE_CONNECTION::FULL );
            }

            BOOST_CHECK_EQUAL( drc["errors"].get<int>(), 0 );
            BOOST_TEST_MESSAGE( "g474 VBUS " << name << ": " << area[name] << " mm2" );
        }
    }

    BOOST_CHECK_LT( area["grow1"], area["grow3"] );
    BOOST_CHECK_GE( area["fill"], area["grow3"] );
}


/**
 * kicad-cli's pour flags: --plane-grow (a length or fill), --plane-neck, --plane-min-width,
 * --plane-background-width, --plane-bridge, --plane-sliver, --plane-close (0 kept: bays off) and
 * --plane-antipad-gap set
 * the field's settings for the run (kept in the report's field); --plane-grow that is neither is
 * refused.
 */
BOOST_AUTO_TEST_CASE( CliPlaneFlags )
{
    const fs::path out = tempOut( "cli_plane_flags" );
    const fs::path board = dataDir() / "dock-mini" / "dock-mini.kicad_pcb";

    fs::create_directories( out );

    auto run = [&]( const char* aName, const char* aGrow )
               {
                   PCBNEW_JOBS_HANDLER                  handler( nullptr );
                   std::unique_ptr<JOB_PCB_ROUTE_FIELD> job = std::make_unique<JOB_PCB_ROUTE_FIELD>();

                   job->m_filename = wxPath( board );
                   job->m_fieldFile = wxPath( dataDir() / "field_dock_hub.json" );
                   job->m_outputBoard = wxPath( out / ( std::string( aName ) + ".kicad_pcb" ) );
                   job->m_reportPath = wxPath( out / ( std::string( aName ) + ".json" ) );
                   job->m_stack = wxS( "power-plane" );
                   job->m_planeGrow = wxString::FromUTF8( aGrow );
                   job->m_planeNeck = 0.35;
                   job->m_planeMinWidth = 0.25;
                   job->m_planeBackgroundWidth = 1.25;
                   job->m_planeBridge = 0.45;
                   job->m_planeSliver = 0.0;
                   job->m_planeClose = 3.0;
                   job->m_planeAntipadGap = 0.22;
                   return handler.JobRouteField( job.get() );
               };

    BOOST_REQUIRE_EQUAL( run( "fill", "fill" ), CLI::EXIT_CODES::SUCCESS );

    const json fill = loadJobText( out / "fill.json" );

    BOOST_CHECK_CLOSE( fill["field"]["settings"]["plane_grow"].get<double>(), -1.0, 1e-9 );
    BOOST_CHECK_CLOSE( fill["field"]["settings"]["plane_neck"].get<double>(), 0.35, 1e-9 );
    BOOST_CHECK_CLOSE( fill["field"]["settings"]["plane_min_width"].get<double>(), 0.25, 1e-9 );
    BOOST_CHECK_CLOSE( fill["field"]["settings"]["plane_background_width"].get<double>(), 1.25, 1e-9 );
    BOOST_CHECK_CLOSE( fill["field"]["settings"]["plane_bridge"].get<double>(), 0.45, 1e-9 );
    BOOST_CHECK_EQUAL( fill["field"]["settings"]["plane_sliver"].get<double>(), 0.0 );
    BOOST_CHECK_CLOSE( fill["field"]["settings"]["plane_close"].get<double>(), 3.0, 1e-9 );
    BOOST_CHECK_CLOSE( fill["field"]["settings"]["plane_antipad_gap"].get<double>(), 0.22, 1e-9 );

    BOOST_REQUIRE_EQUAL( run( "two", "2" ), CLI::EXIT_CODES::SUCCESS );
    BOOST_CHECK_CLOSE( loadJobText( out / "two.json" )["field"]["settings"]["plane_grow"].get<double>(),
                       2.0, 1e-9 );

    BOOST_CHECK_EQUAL( run( "bad", "lots" ), CLI::EXIT_CODES::ERR_ARGS );
}


/**
 * The cross-check through kicad-cli: the plan's self-check against KiCad's fill.  On Dock Mini
 * (a hub on U1, the power stack, VBUS_C the background so +5V a region by the planner's rule) and G474 (VBUS 2 mm wide, a region by
 * the rule), every plane of the power layer the core checked has KiCad's unconnected items on its
 * net equal to its pieces - 1 (plane_match), in the report's planes and its summary; no "plane
 * match" problem.
 */
BOOST_AUTO_TEST_CASE( CliPlaneMatch )
{
    const fs::path out = tempOut( "cli_plane_match" );

    fs::create_directories( out );

    // G474's field: a hub on U1, VBUS 2 mm wide
    {
        std::unique_ptr<BOARD> g474 = KI_TEST::ReadBoardFromFileOrStream(
                ( dataDir() / "g474" / "g474.kicad_pcb" ).string() );
        BOOST_REQUIRE( g474 );

        const FOOTPRINT* u1 = g474->FindFootprintByReference( wxS( "U1" ) );
        BOOST_REQUIRE( u1 );

        const json f = { { "version", 3 },
                         { "units", "mm" },
                         { "settings", { { "rail_widths", { { "VBUS", 2.0 } } } } },
                         { "shapes", json::array( { { { "kind", "hub" }, { "id", "hub1" },
                                                      { "points", json::array( { json::array(
                                                              { pcbIUScale.IUTomm( u1->GetPosition().x ),
                                                                pcbIUScale.IUTomm( u1->GetPosition().y ) } ) } ) } } } ) } };

        std::ofstream( out / "g474_field.json" ) << f.dump( 1 ) << "\n";
    }

    struct CASE
    {
        const char* name;
        fs::path    board;
        fs::path    field;
        const char* power;   ///< The background (empty: the rail with the most pads)
    };

    // Dock Mini with VBUS_C the background: +5V (11 pads) a region by the rule
    const CASE cases[] = { { "dock", dataDir() / "dock-mini" / "dock-mini.kicad_pcb",
                             dataDir() / "field_dock_hub.json", "VBUS_C" },
                           { "g474", dataDir() / "g474" / "g474.kicad_pcb", out / "g474_field.json",
                             "" } };

    for( const CASE& c : cases )
    {
        BOOST_TEST_CONTEXT( c.name )
        {
            PCBNEW_JOBS_HANDLER                  handler( nullptr );
            std::unique_ptr<JOB_PCB_ROUTE_FIELD> job = std::make_unique<JOB_PCB_ROUTE_FIELD>();

            job->m_filename = wxPath( c.board );
            job->m_fieldFile = wxPath( c.field );
            job->m_outputBoard = wxPath( out / ( std::string( c.name ) + ".kicad_pcb" ) );
            job->m_reportPath = wxPath( out / ( std::string( c.name ) + ".json" ) );
            job->m_stack = wxS( "power-plane" );
            job->m_powerNet = wxString::FromUTF8( c.power );

            BOOST_REQUIRE_EQUAL( handler.JobRouteField( job.get() ), CLI::EXIT_CODES::SUCCESS );

            const json rep = loadJobText( out / ( std::string( c.name ) + ".json" ) );
            const json& matches = rep["summary"]["plane_match"];
            int         regions = 0;

            BOOST_CHECK_GE( matches.size(), 2 );   // a region and the background at least

            for( const json& m : matches )
            {
                BOOST_TEST_CONTEXT( m.dump() )
                {
                    BOOST_CHECK( m["match"].get<bool>() );
                    BOOST_CHECK_EQUAL( m["kicad_unconnected"].get<int>(), m["pieces"].get<int>() - 1 );
                }
            }

            for( const json& pl : rep["summary"]["planes"] )
            {
                if( pl.contains( "pieces" ) )
                    BOOST_CHECK( pl["plane_match"].get<bool>() );

                regions += pl["kind"].get<std::string>() == "region" ? 1 : 0;
            }

            BOOST_CHECK_GE( regions, 1 );

            for( const json& p : rep["route"]["problems"] )
                BOOST_CHECK_NE( p["kind"].get<std::string>(), "plane match" );
        }
    }
}


/**
 * Per-shape strength (core e5150b6): a shape's strength round-trips through the field file (and
 * the description the board keeps), is not written at 1, and reaches the scene's field spec.
 */
BOOST_AUTO_TEST_CASE( StrengthRoundTrip )
{
    FIELD_DEF def;
    FIELD_SHAPE a;
    FIELD_SHAPE b;

    a.m_kind = FIELD_SHAPE::KIND::HUB;
    a.m_points = { VECTOR2I( pcbIUScale.mmToIU( 20 ), pcbIUScale.mmToIU( 12 ) ) };
    b = a;
    b.m_points = { VECTOR2I( pcbIUScale.mmToIU( 31 ), pcbIUScale.mmToIU( 13 ) ) };
    b.m_strength = 0.25;
    def.m_shapes = { a, b };
    def.Tidy();

    const json file = FieldDefToFile( def );
    FIELD_DEF  back;
    wxString   why;

    BOOST_REQUIRE_MESSAGE( FieldDefFromFile( file.dump(), back, why ), utf8( why ) );
    BOOST_REQUIRE_EQUAL( back.m_shapes.size(), 2 );
    BOOST_CHECK_EQUAL( back.m_shapes[0].m_strength, 1.0 );
    BOOST_CHECK_CLOSE( back.m_shapes[1].m_strength, 0.25, 1e-9 );
    BOOST_CHECK( file.dump().find( "strength" ) != std::string::npos );

    FIELD_DEF again;
    BOOST_REQUIRE( again.FromJson( def.ToJson() ) );
    BOOST_CHECK( again == def );

    // At 1 nothing is written
    def.m_shapes[1].m_strength = 1.0;
    BOOST_CHECK( FieldDefToFile( def ).dump().find( "strength" ) == std::string::npos );

    // The scene's field: the shapes' strengths as set
    def.m_shapes[1].m_strength = 0.5;

    std::unique_ptr<BOARD> brd = KI_TEST::ReadBoardFromFileOrStream(
            ( dataDir() / "dock-mini" / "dock-mini.kicad_pcb" ).string() );
    BOOST_REQUIRE( brd );

    FIELD_SCENE scene;
    BOOST_REQUIRE( FieldBuildScene( brd.get(), def, {}, scene ) );
    BOOST_REQUIRE( scene.m_shapes.m_field );
    BOOST_REQUIRE_EQUAL( scene.m_shapes.m_spec.shapes.size(), 2 );
    BOOST_CHECK_EQUAL( scene.m_shapes.m_spec.shapes[0].strength, 1.0 );
    BOOST_CHECK_CLOSE( scene.m_shapes.m_spec.shapes[1].strength, 0.5, 1e-9 );
}


/**
 * Two hubs on Dock Mini (the core's dock_2hub), the second at strength 1 and at 0.5: both route
 * complete and DRC clean with the zones refilled, the reload keeps the strength, and the weaker
 * hub's well gives a different plan.
 */
BOOST_AUTO_TEST_CASE( StrengthTwoHubs )
{
    std::map<std::string, std::string> plans;

    for( const char* name : { "s100", "s050" } )
    {
        BOOST_TEST_CONTEXT( name )
        {
            FIELD_DRIVE drive;
            BOOST_REQUIRE( drive.Run( dataDir() / ( std::string( "drive_dock_2hub_" ) + name + ".json" ),
                                      tempOut( std::string( "dock_2hub_" ) + name ) ) );

            const json routed = drive.Step( 4 );
            const json drc = drive.Step( 5 );
            const json reload = drive.Step( 6 );

            BOOST_REQUIRE( routed["ok"].get<bool>() );
            BOOST_CHECK( routed["field"].get<bool>() );
            BOOST_CHECK( routed["left_out"].empty() );
            BOOST_CHECK_EQUAL( routed["connections"].get<int>(), routed["needed"].get<int>() );
            checkOnBoard( routed, drc );
            BOOST_CHECK( drc["by_kind"].empty() );
            BOOST_CHECK( reload["same_description"].get<bool>() );

            const double strength = drive.Field()->Def().m_shapes.at( 1 ).m_strength;
            BOOST_CHECK_CLOSE( strength, std::string( name ) == "s050" ? 0.5 : 1.0, 1e-9 );

            plans[name] = PCB_ROUTE_FIELD::CopperDigest( drive.Field()->Copper() );
        }
    }

    BOOST_CHECK( plans["s100"] != plans["s050"] );
}


BOOST_AUTO_TEST_SUITE_END()
