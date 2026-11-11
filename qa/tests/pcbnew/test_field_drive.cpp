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
#include <zone.h>

#include <generators/pcb_route_field.h>
#include <router/field_def.h>
#include <router/field_scene.h>
#include <router/field_worker.h>

#include <field_core/field_json.h>

#include <nlohmann/json.hpp>

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <vector>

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

                editor.DropHub( foot->GetPosition(), foot );
            }
            else
            {
                const VECTOR2I at = jsonMm( arg );
                editor.DropHub( at, nullptr );
            }

            r["at"] = mmPoint( m_def.m_shapes.front().m_points.front() );
            r["snapped"] = !m_def.m_shapes.front().m_snaps.empty();
        }
        else if( key == "stroke" )
        {
            // {"stroke": [[x,y], ...]}: clicked in order, Enter; an end on a footprint snaps
            if( !arg.is_array() || arg.size() < 2 )
                throw MALFORMED( "a stroke has two points or more" );

            for( size_t k = 0; k < arg.size(); k++ )
            {
                const VECTOR2I at = jsonMm( arg[k] );
                editor.PenClick( at, k == 0 ? FieldFootprintAt( m_board.get(), at ) : nullptr );
            }

            const VECTOR2I last = jsonMm( arg.back() );

            if( !editor.PenFinish( FieldFootprintAt( m_board.get(), last ) ) )
                return fail( "the stroke has fewer than two points" );

            json snaps = json::array();

            for( const auto& [index, snap] : m_def.m_shapes.front().m_snaps )
                snaps.push_back( { { "index", index }, { "ref", utf8( snap.m_reference ) } } );

            r["snaps"] = snaps;
        }
        else if( key == "move_point" )
        {
            // [shape, index, x, y]
            const VECTOR2I at = fromMm( arg.at( 2 ).get<double>(), arg.at( 3 ).get<double>() );
            editor.MovePoint( arg.at( 0 ).get<int>(), arg.at( 1 ).get<int>(), at,
                              FieldFootprintAt( m_board.get(), at ) );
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

    // ---- Route ----

    json& route( json& r )
    {
        const std::set<KIID> own = m_field ? m_field->CopperIds() : std::set<KIID>();
        FIELD_DEF            def = m_def;

        def.FollowSnaps( m_board.get() );

        auto scene = std::make_shared<FIELD_SCENE>();

        if( !FieldBuildScene( m_board.get(), def, own, *scene ) )
        {
            r["ok"] = false;
            r["why"] = utf8( scene->m_why );
            return r;
        }

        std::shared_ptr<FIELD_RESULT> result = FIELD_WORKER::PlanNow( scene, scene->m_scene.chart,
                                                                      m_planner, m_plannerKey );

        if( !result->Ok() )
        {
            r["ok"] = false;
            r["why"] = "the planner stopped: " + result->m_error;
            return r;
        }

        const FIELD_METERS meters = FieldMeters( result->m_plan, *scene, m_board.get() );

        describe( r, *scene, *result, meters );

        // The plan as the core writes it, to compare with the core's own runs
        std::ofstream( m_outDir / ( "plan_" + std::to_string( ++m_routes ) + ".json" ) )
                << js::dump( fp::plan_to_json( result->m_plan, scene->m_scene ), 1 ) << "\n";

        std::vector<BOARD_ITEM*> made = FieldMakeCopper( result->m_plan, *scene, m_board.get() );

        if( !m_field )
        {
            m_field = new PCB_ROUTE_FIELD( m_board.get() );
            m_field->SetName( wxS( "Field 1" ) );
            m_board->Add( m_field, ADD_MODE::APPEND );
        }

        char digest[24];
        snprintf( digest, sizeof digest, "%016llx", (unsigned long long) result->m_plan.digest );

        m_def = def;
        m_field->SetDef( def );
        replaceCopper( m_field, made );
        m_field->TakeBuilt( meters, digest, m_board.get() );

        r["items"] = (int) made.size();
        r["ok"] = true;
        return r;
    }

    void describe( json& r, const FIELD_SCENE& aScene, const FIELD_RESULT& aResult,
                   const FIELD_METERS& m )
    {
        const fp::Rules& rules = aScene.m_scene.rules;

        r["layers"] = { { "front", aScene.m_scene.layer_names[FIELD_FRONT] },
                        { "lane", aScene.m_scene.layer_names[FIELD_LANE] },
                        { "hop", aScene.m_scene.layer_names[FIELD_HOP] },
                        { "ground", aScene.m_scene.layer_names[FIELD_GROUND] } };
        r["rules"] = { { "track", rules.track }, { "clearance", rules.clearance },
                       { "via", rules.via }, { "drill", rules.drill }, { "edge", rules.edge },
                       { "hole_clearance", rules.hole_clearance },
                       { "pitch", rules.track + rules.clearance } };
        r["ground"] = utf8( aScene.m_ground );
        r["signals"] = (int) aScene.m_signals.size();
        r["rails"] = json::array();

        for( size_t k = 0; k < aScene.m_rails.size(); k++ )
            r["rails"].push_back( utf8( aScene.m_rails[k] ) );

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
        r["room"] = { { "lanes_used", m.m_lanesUsed }, { "lanes_room", m.m_lanesRoom },
                      { "hops_used", m.m_hopsUsed }, { "hops_room", m.m_hopsRoom } };
        r["tracks"] = m.m_tracks;
        r["vias"] = m.m_vias;
        r["planner_reused"] = aResult.m_reused;
        r["plan_s"] = aResult.m_seconds;

        json timing = json::object();

        for( const auto& [phase, secs] : aResult.m_plan.timing )
            timing[phase] = secs;

        r["timing_s"] = timing;

        json left = json::array();

        for( const FIELD_METERS::LEFT& l : m.m_leftOut )
            left.push_back( { { "net", utf8( l.m_net ) }, { "reason", utf8( l.m_reason ) },
                              { "missing", l.m_missing } } );

        for( const FIELD_METERS::LEFT& l : m.m_stuckPads )
            left.push_back( { { "net", utf8( l.m_net ) }, { "reason", utf8( l.m_reason ) },
                              { "pad", utf8( l.m_ref + wxS( "." ) + l.m_pad ) } } );

        r["left_out"] = left;
    }

    void replaceCopper( PCB_ROUTE_FIELD* aField, const std::vector<BOARD_ITEM*>& aNew )
    {
        for( BOARD_ITEM* old : aField->Copper() )
        {
            aField->RemoveItem( old );
            m_board->Remove( old );
            delete old;
        }

        for( BOARD_ITEM* item : aNew )
        {
            m_board->Add( item, ADD_MODE::APPEND );
            aField->AddItem( item );
        }

        m_board->BuildConnectivity();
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
            replaceCopper( aField, made );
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
        int count = 0;

        for( ZONE* zone : m_board->Zones() )
            count += zone->GetIsRuleArea() ? 0 : 1;

        KI_TEST::FillZones( m_board.get() );
        m_board->BuildConnectivity();
        r["refilled_zones"] = count;
    }

    /// The class of a net as the field took it.
    std::string classOf( const wxString& aNet )
    {
        FIELD_SCENE scene;

        if( m_classes.empty() )
        {
            FieldBuildScene( m_board.get(), m_def, m_field ? m_field->CopperIds() : std::set<KIID>(),
                             scene );

            for( const wxString& n : scene.m_signals )
                m_classes[n] = "signal";

            for( const wxString& n : scene.m_rails )
                m_classes[n] = "rail";

            if( !scene.m_ground.IsEmpty() )
                m_classes[scene.m_ground] = "ground";
        }

        auto it = m_classes.find( aNet );
        return it == m_classes.end() ? "other" : it->second;
    }

    void drc( json& r )
    {
        BOARD_DESIGN_SETTINGS&     bds = m_board->GetDesignSettings();
        std::map<std::string, int> errors;
        std::map<std::string, int> unconnected;
        std::set<std::string>      unconnectedNets;
        int                        warnings = 0;
        json                       ours = json::array();
        std::set<KIID>             own = m_field ? m_field->CopperIds() : std::set<KIID>();

        m_classes.clear();

        bds.m_DRCEngine->SetViolationHandler(
                [&]( const std::shared_ptr<DRC_ITEM>& aItem, const VECTOR2I& aPos, int aLayer,
                     const std::function<void( PCB_MARKER* )>& aPathGenerator )
                {
                    const SEVERITY severity = bds.GetSeverity( aItem->GetErrorCode() );

                    if( aItem->GetErrorCode() == DRCE_UNCONNECTED_ITEMS )
                    {
                        BOARD_ITEM* item = m_board->ResolveItem( aItem->GetMainItemID(), true );

                        if( BOARD_CONNECTED_ITEM* c = dynamic_cast<BOARD_CONNECTED_ITEM*>( item ) )
                        {
                            unconnected[classOf( c->GetNetname() )]++;
                            unconnectedNets.insert( utf8( c->GetNetname() ) );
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

                    errors[utf8( aItem->GetSettingsKey() )]++;

                    for( const KIID& id : { aItem->GetMainItemID(), aItem->GetAuxItemID() } )
                    {
                        if( own.count( id ) && ours.size() < 30 )
                        {
                            ours.push_back( { { "kind", utf8( aItem->GetSettingsKey() ) },
                                              { "words", utf8( aItem->GetErrorMessage( false ) ) },
                                              { "at", mmPoint( aPos ) } } );
                            break;
                        }
                    }
                } );

        bds.m_DRCEngine->RunTests( EDA_UNITS::MM, true, false );
        bds.m_DRCEngine->ClearViolationHandler();

        int total = 0;

        for( const auto& [k, n] : errors )
            total += n;

        r["errors"] = total;
        r["by_kind"] = errors;
        r["warnings"] = warnings;
        r["unconnected"] = unconnected;
        r["unconnected_nets"] = unconnectedNets;
        r["field_copper"] = ours;

        // Connections made, per class, as KiCad counts them (what is left unconnected)
        if( m_field )
        {
            FIELD_SCENE scene;
            FieldBuildScene( m_board.get(), m_def, m_field->CopperIds(), scene );

            r["signal_connected"] = scene.m_signalOf - unconnected["signal"];
            r["signal_of"] = scene.m_signalOf;
            r["rail_connected"] = scene.m_railOf - unconnected["rail"];
            r["rail_of"] = scene.m_railOf;
        }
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
    std::map<wxString, std::string> m_classes;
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


BOOST_AUTO_TEST_SUITE( FieldDrive )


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
 * zones refilled; the field survives a save and load; moving U1 (the hub's part) plans again.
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

    // U1 moved: the hub follows it and the field plans again, still complete
    const json moved = drive.Step( 4 );

    BOOST_REQUIRE_EQUAL( moved["fields_checked"].size(), 1 );
    BOOST_CHECK( moved["fields_checked"][0]["rebuilt"].get<bool>() );
    BOOST_CHECK( moved["fields_checked"][0]["changed"].get<bool>() );

    const json drc2 = drive.Step( 5 );
    BOOST_CHECK_EQUAL( drc2["errors"].get<int>(), 0 );

    const FIELD_SHAPE& hub = drive.Field()->Def().m_shapes.front();
    FOOTPRINT*         u1 = drive.Board()->FindFootprintByReference( wxS( "U1" ) );

    BOOST_REQUIRE( u1 );
    BOOST_CHECK( hub.m_points.front() == u1->GetPosition() );
}


/// A stroke from J1 to R1..R4: its ends snap to their parts; it routes completely.
BOOST_AUTO_TEST_CASE( Stroke )
{
    FIELD_DRIVE drive;
    BOOST_REQUIRE( drive.Run( dataDir() / "drive_stroke.json", tempOut( "stroke" ) ) );

    const json drawn = drive.Step( 0 );
    const json routed = drive.Step( 1 );
    const json drc = drive.Step( 2 );

    BOOST_CHECK_EQUAL( drawn["snaps"].size(), 2 );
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


/// The tool's gestures on a description: hub, pen, drag, delete; and the JSON round trip.
BOOST_AUTO_TEST_CASE( EditorGestures )
{
    FIELD_DEF    def;
    FIELD_EDITOR ed( def );

    ed.DropHub( fromMm( 10, 10 ), nullptr );
    BOOST_REQUIRE_EQUAL( def.m_shapes.size(), 1 );
    BOOST_CHECK( def.m_shapes[0].m_kind == FIELD_SHAPE::KIND::HUB );

    ed.PenClick( fromMm( 0, 0 ), nullptr );
    ed.PenClick( fromMm( 0, 0 ), nullptr );   // a double-click's first half: nothing
    ed.PenClick( fromMm( 10, 0 ), nullptr );
    ed.PenClick( fromMm( 20, 5 ), nullptr );
    BOOST_CHECK( ed.Drawing() );
    BOOST_CHECK( ed.PenFinish() );
    BOOST_REQUIRE_EQUAL( def.m_shapes.size(), 1 );
    BOOST_CHECK_EQUAL( def.m_shapes[0].m_points.size(), 3 );

    auto hit = ed.HitHandle( fromMm( 10.1, 0.1 ), pcbIUScale.mmToIU( 0.5 ) );
    BOOST_REQUIRE( hit );
    BOOST_CHECK_EQUAL( hit->second, 1 );

    ed.MovePoint( 0, 1, fromMm( 10, 3 ), nullptr );
    BOOST_CHECK( def.m_shapes[0].m_points[1] == fromMm( 10, 3 ) );

    def.m_settings.m_railWidths[wxS( "+5V" )] = 0.5;
    def.m_settings.m_markedNets = wxS( "USB_*" );

    FIELD_DEF again;
    BOOST_REQUIRE( again.FromJson( def.ToJson() ) );
    BOOST_CHECK_EQUAL( again.ToJson(), def.ToJson() );
    BOOST_CHECK( again == def );

    ed.DeletePoint( 0, 1 );
    BOOST_CHECK_EQUAL( def.m_shapes[0].m_points.size(), 2 );
    ed.DeletePoint( 0, 1 );
    BOOST_CHECK( def.m_shapes.empty() );

    // A stroke of one click is dropped
    ed.PenClick( fromMm( 0, 0 ), nullptr );
    BOOST_CHECK( !ed.PenFinish() );
    BOOST_CHECK( def.m_shapes.empty() );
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
    ed.DropHub( fromMm( 20, 15 ), nullptr );

    auto scene = std::make_shared<FIELD_SCENE>();
    BOOST_REQUIRE( FieldBuildScene( board.get(), def, {}, *scene ) );

    FIELD_WORKER worker;
    int          heard = 0;
    worker.SetDone( [&]( std::shared_ptr<FIELD_RESULT> ) { heard++; } );

    uint64_t last = 0;

    for( int k = 0; k < 5; k++ )
    {
        fp::ChartSpec chart = scene->m_scene.chart;
        chart.at = chart.at + fp::V( 0.2 * k, 0.1 * k );
        last = worker.Submit( scene, chart );
    }

    std::shared_ptr<FIELD_RESULT> result = worker.Wait( last );

    BOOST_REQUIRE( result );
    BOOST_CHECK_EQUAL( result->m_id, last );
    BOOST_CHECK( result->Ok() );
    BOOST_CHECK( !worker.Busy() );
    BOOST_CHECK( heard >= 1 && heard <= 5 );

    // The same board, the hub moved: the preparation is reused
    fp::ChartSpec chart = scene->m_scene.chart;
    chart.at = chart.at + fp::V( 1, 0 );
    result = worker.Wait( worker.Submit( scene, chart ) );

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
            ed.DropHub( fromMm( 20, 15 ), nullptr );
        }
        else
        {
            ed.PenClick( fromMm( 2, 25 ), nullptr );
            ed.PenClick( fromMm( 20, 10 ), nullptr );
            ed.PenClick( fromMm( 38, 20 ), nullptr );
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


BOOST_AUTO_TEST_SUITE_END()
