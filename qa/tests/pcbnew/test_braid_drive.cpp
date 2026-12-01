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
#include <connectivity/connectivity_data.h>
#include <drc/drc_engine.h>
#include <drc/drc_item.h>
#include <footprint.h>
#include <netinfo.h>
#include <pad.h>
#include <pcb_shape.h>
#include <pcb_track.h>
#include <pcb_io/kicad_sexpr/pcb_io_kicad_sexpr.h>
#include <pcbnew_utils/board_file_utils.h>
#include <pcbnew_utils/board_test_utils.h>
#include <settings/settings_manager.h>
#include <zone.h>
#include <generators/pcb_braid.h>

#include <router/pns_arc.h>
#include <router/pns_braid_placer.h>
#include <router/pns_kicad_iface.h>
#include <router/pns_node.h>
#include <router/pns_router.h>
#include <router/pns_routing_settings.h>
#include <router/pns_segment.h>
#include <router/pns_sizes_settings.h>
#include <router/pns_via.h>

#include <nlohmann/json.hpp>

#include "braid_qa_svg.h"
#include "braid_river_drive.h"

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


/**
 * BraidDrive: the braid router without its window.  An agent writes a job, runs this suite, and
 * reads back pictures and status files; the job is replayed from scratch on every run, so the
 * agent iterates by editing the job and running it again.  See BRAID_DRIVE.md beside this file.
 *
 *   BRAID_JOB=/abs/job.json ./qa/tests/pcbnew/qa_pcbnew --run_test=BraidDrive/Job
 *
 * Job schema (JSON; // comments allowed).  Coordinates are absolute KiCad millimetres, as the
 * board file and the GUI show them.  Spine vertices are numbered from 0 (as "move" and "remove"
 * take them); stages from 1 (as the tool says "join stage 2").
 *
 *   {
 *     "board":     "in.kicad_pcb",     // relative: to the job file's folder
 *     "out_dir":   "dir",              // relative: to the job file's folder; made if missing.
 *                                      // Optional: ./braid_drive_<job name> by default; the
 *                                      // environment's BRAID_OUT, when set, wins over both
 *     "out_board": "out.kicad_pcb",    // optional; relative: to out_dir.  Saved at the end with
 *                                      // every accepted bundle, its .kicad_pro (and .kicad_dru)
 *                                      // copied beside it
 *     "bundles": [
 *       { "name": "A",
 *         "pads": ["J1"] | ["J1.1", "J1.2", ...],   // a footprint's pads, or named pads
 *         "layer": "F.Cu",                          // optional: the front (start) layer
 *         "layer_pair": ["F.Cu", "In2.Cu"],         // optional: the routing layer pair, as
 *                                                   // the frame's; none by default
 *         "steps": [
 *           {"spine": [[x, y], [x, y], ...]},   // first: draw it and finish drawing (editing
 *                                               // begins); later: replace the whole spine
 *           {"snapshot": "a-1"},                // a-1.svg (.png), a-1.json in out_dir
 *           {"move": [index, x, y]},
 *           {"insert": [x, y]} | {"insert": [x, y, reach_mm]},  // reach 2 mm by default
 *           {"remove": index},
 *           {"nudge": [stage, mm]},             // 0 mm takes the nudge back
 *           {"regroup": {"net": "A5", "to": "stage 2" | "alone" | "front" | "current"}},
 *           {"regroup": {"net": "A5", "option": 2}},   // an option index from a snapshot
 *           {"lane_gap": mm},                   // 0: the clearance
 *           {"track_width": mm},                // 0: the net class's; raised to the rules' min
 *           {"via_diameter": mm}, {"via_drill": mm},   // 0: the rules'; raised to the minimums
 *           {"ramp_slope": x},                  // rise over run where lanes spread; 1 is 45 deg
 *           {"uniform_pitch": true},            // one pitch throughout
 *           {"commit_left_out": true},          // accept commits nets left out too (stubs)
 *           {"min_bend_radius": mm},            // 0: the bundle's own; less is raised to it
 *           {"crossing_slope": x},              // 0.15 .. 0.9 (the shortest crossing)
 *           {"crossing_lead": mm},              // straight lead at a stage's vias; 0: none
 *           {"fan_style": "curved" | "45"},
 *           {"fan_min_radius": mm},             // 0: one track pitch
 *           {"fan_stagger": x},                 // 0 .. 0.9; 0.2 by default
 *           {"fan_handle": x},                  // 0.1 (tight) .. 0.5 (loose); 1/3 by default
 *           {"fan_pad_run": mm},                // straight out of the pad first; 0 by default
 *           {"via_fan": true | false},          // pads off the layer reached by vias; on
 *           {"arcs": true | false},             // the curves as arc tracks (on), or chords
 *           {"other_layer": "B.Cu"},
 *           {"peel_offs": true | false},        // nets leave along the way; on by default
 *           {"exit": {"net": "A3", "at": mm | "end" | "auto"}},   // mm along the spine
 *           {"narrowing": "far_edge" | "fixed"},
 *           {"peel_length": mm},                // 0: three track pitches
 *           {"layer_change": {"at": mm, "to": "B.Cu"}},   // the whole bundle, at mm along
 *                                                   // the spine, to its other layer; "none
 *           {"undo": 1}, {"redo": 1},
 *           {"accept": true}                    // as a braid (PCB_BRAID) named as the bundle;
 *                                               // {"accept": {"generator": false}}: loose copper
 *         ] },
 *       { "name": "A2", "reopen": "A",          // an accepted braid (by name, or its index from
 *         "steps": [ ... ] }                    // 0) edited again: steps as above, its copper
 *     ] }                                       // replaced in place at the accept
 *
 * The board's own steps ({"unfill_zones": true}, {"delete": {...}}, {"drc": true} or
 * {"drc": {"refill_zones": true}}) go before the spine or after the accept (drc anywhere); after
 * an accept only they run, any other step is recorded as skipped.  Board steps on braids:
 *
 *   {"regenerate": "A" | 0 | "all"}       // Update: build again from the definition (a no-op
 *                                         // when the copper comes out the same)
 *   {"pad_net": {"pad": "J1.3", "net": "A5"}} | {"pad_net": [{...}, {...}]}   // a pin swap:
 *                                         // all at once, then the braids check themselves
 *   {"move_footprint": {"ref": "J2", "by": [dx, dy]}}   // then the braids check themselves
 *   {"delete": {"pad": "J1.3"}}           // a pad gone; then the braids check themselves
 *
 * "Check themselves" is what pcbnew does after every change (GENERATOR_TOOL::CheckBraids): a
 * braid whose pads changed is built again when the new bundle is clean and no worse, else it
 * keeps its copper and needs attention, the reason with it.  Snapshots and status.json carry
 * "braids": each braid's members, status, nets, digest and which start pads reach their
 * destinations through copper.
 *
 * A step that fails (a bad index, a closed regroup option, a refused accept, a step before the
 * spine) is recorded with its reason in status.json, a snapshot "<bundle>-failed" is written,
 * and the run goes on with the next bundle.  The test fails only on a malformed job or an
 * exception.  An accepted bundle's tracks and vias go into the board as real items, and the
 * router's world is synced again, so later bundles see them as obstacles; board.svg shows
 * every accepted bundle.
 *
 * BraidDrive/Example runs qa/data/pcbnew/braid_test/drive_example.json (band A of the 2-layer
 * test board) to a temporary folder, so the driver cannot rot.
 */
namespace
{

using json = nlohmann::ordered_json;

/// Board items made from what the router commits, kept until the driver hands them to the board.
struct DRIVE_IFACE : public PNS_KICAD_IFACE_BASE
{
    void AddItem( PNS::ITEM* aItem ) override
    {
        BOARD*        board = GetBoard();
        NETINFO_ITEM* net = static_cast<NETINFO_ITEM*>( aItem->Net() );

        if( !net )
            net = NETINFO_LIST::OrphanedItem();

        // As PNS_KICAD_IFACE::createBoardItem() makes them
        switch( aItem->Kind() )
        {
        case PNS::ITEM::SEGMENT_T:
        {
            PNS::SEGMENT* seg = static_cast<PNS::SEGMENT*>( aItem );
            auto          track = std::make_unique<PCB_TRACK>( board );

            track->SetStart( seg->Seg().A );
            track->SetEnd( seg->Seg().B );
            track->SetWidth( seg->Width() );
            track->SetLayer( GetBoardLayerFromPNSLayer( seg->Layers().Start() ) );
            track->SetNet( net );
            m_made.push_back( std::move( track ) );
            break;
        }

        case PNS::ITEM::ARC_T:
        {
            PNS::ARC* arc = static_cast<PNS::ARC*>( aItem );
            auto      track = std::make_unique<PCB_ARC>(
                    board, static_cast<const SHAPE_ARC*>( arc->Shape( -1 ) ) );

            track->SetWidth( arc->Width() );
            track->SetLayer( GetBoardLayerFromPNSLayer( arc->Layers().Start() ) );
            track->SetNet( net );
            m_made.push_back( std::move( track ) );
            break;
        }

        case PNS::ITEM::VIA_T:
        {
            PNS::VIA* via = static_cast<PNS::VIA*>( aItem );
            auto      board_via = std::make_unique<PCB_VIA>( board );

            board_via->SetPosition( via->Pos() );
            board_via->SetWidth( PADSTACK::ALL_LAYERS, via->Diameter( 0 ) );
            board_via->SetDrill( via->Drill() );
            board_via->SetNet( net );
            board_via->SetViaType( via->ViaType() );     // before SetLayerPair()
            board_via->Padstack().SetUnconnectedLayerMode( via->UnconnectedLayerMode() );
            board_via->SetIsFree( via->IsFree() );
            board_via->SetLayerPair( GetBoardLayerFromPNSLayer( via->Layers().Start() ),
                                     GetBoardLayerFromPNSLayer( via->Layers().End() ) );
            m_made.push_back( std::move( board_via ) );
            break;
        }

        default:
            break;
        }
    }

    void Commit() override { m_commits++; }

    /// The net names the tool would show (the base interface knows none).
    wxString GetNetName( PNS::NET_HANDLE aNet ) const override
    {
        return aNet ? static_cast<NETINFO_ITEM*>( aNet )->GetNetname() : wxString();
    }

    int GetNetCode( PNS::NET_HANDLE aNet ) const override
    {
        return aNet ? static_cast<NETINFO_ITEM*>( aNet )->GetNetCode() : -1;
    }

    std::vector<std::unique_ptr<PCB_TRACK>> m_made;
    int                                     m_commits = 0;
};


std::string utf8( const wxString& aText )
{
    return std::string( aText.ToUTF8() );
}


double toMm( double aIU )
{
    return std::round( aIU ) / 1e6;
}


/// Millimetres in words, to a tenth of a mm
std::string mmText( double aMm )
{
    char buf[32];
    std::snprintf( buf, sizeof( buf ), "%.1f", aMm );
    return buf;
}


json pointJson( const VECTOR2I& aP )
{
    return json::array( { aP.x / 1e6, aP.y / 1e6 } );
}


VECTOR2I fromMm( double aX, double aY )
{
    return VECTOR2I( pcbIUScale.mmToIU( aX ), pcbIUScale.mmToIU( aY ) );
}


const char* problemKind( PNS::BRAID_BUNDLE::PROBLEM_KIND aKind )
{
    using KIND = PNS::BRAID_BUNDLE::PROBLEM_KIND;

    switch( aKind )
    {
    case KIND::CORNER:       return "CORNER";
    case KIND::SQUEEZED:     return "SQUEEZED";
    case KIND::BLOCKED_BOTH: return "BLOCKED_BOTH";
    case KIND::NO_VIA_SPOT:  return "NO_VIA_SPOT";
    case KIND::OVERRUN:      return "OVERRUN";
    case KIND::FAN_ROOM:     return "FAN_ROOM";
    case KIND::UNSETTLED:    return "UNSETTLED";
    }

    return "?";
}


const char* fanHow( PNS::BRAID_BUNDLE::FAN_HOW aHow )
{
    using HOW = PNS::BRAID_BUNDLE::FAN_HOW;

    switch( aHow )
    {
    case HOW::NONE:     return "NONE";
    case HOW::STRAIGHT: return "STRAIGHT";
    case HOW::SHAPED:   return "SHAPED";
    case HOW::HOP:      return "HOP";
    case HOW::DOWN:     return "DOWN";
    case HOW::WALKED:   return "WALKED";
    }

    return "?";
}


const char* viaTypeName( VIATYPE aType )
{
    switch( aType )
    {
    case VIATYPE::THROUGH:     return "through";
    case VIATYPE::BLIND:       return "blind";
    case VIATYPE::BURIED:      return "buried";
    case VIATYPE::MICROVIA:    return "micro";
    case VIATYPE::NOT_DEFINED: return "undefined";
    }

    return "?";
}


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


/// A board item in words, as an agent would look for it: "pad J1.3", "hole H2", "track", "via".
std::string itemWords( const BOARD_ITEM* aItem )
{
    if( !aItem )
        return "bundle piece";

    switch( aItem->Type() )
    {
    case PCB_PAD_T:
    {
        const PAD*       pad = static_cast<const PAD*>( aItem );
        const FOOTPRINT* fp = pad->GetParentFootprint();
        const std::string ref = fp ? utf8( fp->GetReference() ) : std::string( "?" );

        if( pad->GetAttribute() == PAD_ATTRIB::NPTH )
            return "hole " + ref;

        return "pad " + ref + "." + utf8( pad->GetNumber() );
    }

    case PCB_TRACE_T: return "track";
    case PCB_ARC_T:   return "arc track";
    case PCB_VIA_T:   return "via";

    case PCB_ZONE_T:
    {
        const ZONE*       zone = static_cast<const ZONE*>( aItem );
        const std::string name = utf8( zone->GetZoneName() );

        return std::string( zone->GetIsRuleArea() ? "keepout" : "zone" )
               + ( name.empty() ? std::string() : " " + name );
    }

    case PCB_SHAPE_T:
        if( aItem->GetLayer() == Edge_Cuts )
            return "board edge";

        return "drawing on " + utf8( LSET::Name( aItem->GetLayer() ) );

    default:          return utf8( aItem->GetClass() );
    }
}


/// What a collision hit, as a kind: the router's kind of item, but keepouts and board edges
/// (which the router holds as solids, as it holds pads) for what they are.
std::string obstacleKind( PNS::ITEM::PnsKind aKind, const BOARD_ITEM* aParent )
{
    if( aParent && aParent->Type() == PCB_ZONE_T )
        return static_cast<const ZONE*>( aParent )->GetIsRuleArea() ? "keepout" : "zone";

    if( aParent && aParent->Type() == PCB_SHAPE_T )
        return aParent->GetLayer() == Edge_Cuts ? "board edge" : "drawing";

    // Text, dimensions and the like
    if( aKind == PNS::ITEM::SOLID_T && aParent && aParent->Type() != PCB_PAD_T )
        return utf8( aParent->GetClass() );

    return kindName( aKind );
}


/// A job's path: absolute as it is, else relative to aBase.
std::filesystem::path resolve( const std::string& aPath, const std::filesystem::path& aBase )
{
    std::filesystem::path p( aPath );
    return p.is_absolute() ? p : aBase / p;
}


/// A job the driver cannot read.
struct MALFORMED : public std::runtime_error
{
    using std::runtime_error::runtime_error;
};


/// One bundle's record in status.json.
struct BUNDLE_RECORD
{
    std::string name;
    json        steps = json::array();
    bool        accepted = false;
    bool        failed = false;
    std::string why;
    int         tracks = 0;
    int         vias = 0;
    VECTOR2I    label;          ///< Where board.svg names it.
    bool        hasLabel = false;
};


class BRAID_DRIVE
{
public:
    BRAID_DRIVE() : m_routingSettings( nullptr, "" ) {}

    /**
     * Run the job in aJobFile; aOutDir, when given, replaces the job's out_dir.  False when the
     * job is malformed or something threw (the reason in Error()); a failed step is not that.
     */
    bool Run( const std::filesystem::path& aJobFile,
              const std::optional<std::filesystem::path>& aOutDir = std::nullopt )
    {
        try
        {
            std::ifstream in( aJobFile );

            if( !in )
                return fail( "cannot read the job " + aJobFile.string() );

            m_job = json::parse( in, nullptr, true, true );
            m_base = aJobFile.parent_path();

            if( !m_job.contains( "board" ) || !m_job.contains( "bundles" ) )
                return fail( "the job needs \"board\" and \"bundles\"" );

            if( aOutDir )
                m_outDir = *aOutDir;
            else if( m_job.contains( "out_dir" ) )
                m_outDir = resolve( m_job["out_dir"].get<std::string>(), m_base );
            else
                m_outDir = std::filesystem::current_path()
                           / ( "braid_drive_" + aJobFile.stem().string() );
            std::filesystem::create_directories( m_outDir );

            if( !loadBoard( resolve( m_job["board"].get<std::string>(), m_base ) ) )
                return false;

            for( const json& bundle : m_job["bundles"] )
                runBundle( bundle );

            if( m_job.contains( "out_board" ) )
                saveBoard( resolve( m_job["out_board"].get<std::string>(), m_outDir ) );

            boardPicture();
            writeStatus();
            return m_error.empty();
        }
        catch( const std::exception& e )
        {
            fail( std::string( "exception: " ) + e.what() );
            writeStatus();
            return false;
        }
    }

    const std::string& Error() const { return m_error; }

    const std::vector<BUNDLE_RECORD>& Records() const { return m_records; }

    const std::filesystem::path& OutBoard() const { return m_outBoard; }

    const std::filesystem::path& OutDir() const { return m_outDir; }

    /// The accepted braids, in order (owned by Board()).
    const std::vector<PCB_BRAID*>& Braids() const { return m_braids; }

    BOARD* Board() const { return m_board.get(); }

private:
    bool fail( const std::string& aWhy )
    {
        if( m_error.empty() )
            m_error = aWhy;

        return false;
    }

    /// As KI_TEST::LoadBoard(), from any path: the project, the board, its custom rules.
    bool loadBoard( const std::filesystem::path& aPath )
    {
        std::filesystem::path pro = aPath;
        std::filesystem::path dru = aPath;

        pro.replace_extension( ".kicad_pro" );
        dru.replace_extension( ".kicad_dru" );
        m_boardPath = aPath;

        if( std::filesystem::exists( pro ) )
            m_settingsManager.LoadProject( wxString::FromUTF8( pro.string() ) );

        m_board = KI_TEST::ReadBoardFromFileOrStream( aPath.string() );

        if( !m_board )
            return fail( "cannot load the board " + aPath.string() );

        if( std::filesystem::exists( pro ) )
            m_board->SetProject( &m_settingsManager.Prj() );

        auto drc = std::make_shared<DRC_ENGINE>( m_board.get(), &m_board->GetDesignSettings() );

        drc->InitEngine( std::filesystem::exists( dru )
                                 ? wxFileName( wxString::FromUTF8( dru.string() ) )
                                 : wxFileName() );
        m_board->GetDesignSettings().m_DRCEngine = drc;
        m_board->BuildListOfNets();
        m_board->BuildConnectivity();

        m_iface.SetBoard( m_board.get() );
        m_router.SetInterface( &m_iface );
        m_router.SyncWorld();
        m_router.LoadSettings( &m_routingSettings );
        m_router.SetMode( PNS::PNS_MODE_ROUTE_BRAID );
        m_router.Settings().SetAllowDRCViolations( true );
        return true;
    }

    PCB_LAYER_ID layerByName( const std::string& aName ) const
    {
        PCB_LAYER_ID layer = m_board->GetLayerID( wxString::FromUTF8( aName ) );

        if( layer == UNDEFINED_LAYER || !IsCopperLayer( layer )
            || !m_board->GetEnabledLayers().Contains( layer ) )
        {
            return UNDEFINED_LAYER;
        }

        return layer;
    }

    /// The bundle's pads as router items, in the order named; empty with the reason in aWhy.
    std::vector<PNS::ITEM*> findPads( const json& aPads, std::string& aWhy )
    {
        std::vector<PNS::ITEM*> items;

        auto add =
                [&]( PAD* aPad )
                {
                    if( PNS::ITEM* item = m_router.GetWorld()->FindItemByParent( aPad ) )
                        items.push_back( item );
                };

        for( const json& entry : aPads )
        {
            const std::string name = entry.get<std::string>();
            const size_t      dot = name.find( '.' );
            const wxString    ref = wxString::FromUTF8( name.substr( 0, dot ) );
            FOOTPRINT*        fp = m_board->FindFootprintByReference( ref );

            if( !fp )
            {
                aWhy = "no footprint " + name.substr( 0, dot );
                return {};
            }

            if( dot == std::string::npos )
            {
                for( PAD* pad : fp->Pads() )
                    add( pad );

                continue;
            }

            // One of pads sharing a number: "J1.3@B.Cu" (the one on that layer) or "J1.3#2"
            // (the second in the footprint's order)
            std::string  number = name.substr( dot + 1 );
            std::string  onLayer;
            int          nth = 1;
            const size_t at = number.find( '@' );
            const size_t hash = number.find( '#' );

            if( at != std::string::npos )
            {
                onLayer = number.substr( at + 1 );
                number = number.substr( 0, at );
            }
            else if( hash != std::string::npos )
            {
                nth = std::atoi( number.c_str() + hash + 1 );
                number = number.substr( 0, hash );
            }

            PAD* pad = nullptr;
            int  seen = 0;

            for( PAD* candidate : fp->Pads() )
            {
                if( candidate->GetNumber() != wxString::FromUTF8( number ) )
                    continue;

                if( !onLayer.empty() )
                {
                    const PCB_LAYER_ID layer = layerByName( onLayer );

                    if( layer != UNDEFINED_LAYER && candidate->IsOnLayer( layer ) )
                    {
                        pad = candidate;
                        break;
                    }
                }
                else if( ++seen == nth )
                {
                    pad = candidate;
                    break;
                }
            }

            if( !pad )
            {
                aWhy = "no pad " + name;
                return {};
            }

            add( pad );
        }

        return items;
    }

    std::string netName( PNS::NET_HANDLE aNet ) const { return utf8( m_iface.GetNetName( aNet ) ); }

    /// The bundle net named aName, or null.
    PNS::NET_HANDLE netByName( const std::string& aName ) const
    {
        for( PNS::NET_HANDLE net : m_placer->BundleNets() )
        {
            if( netName( net ) == aName )
                return net;
        }

        return nullptr;
    }

    void runBundle( const json& aBundle )
    {
        BUNDLE_RECORD record;
        record.name = aBundle.value( "name", "bundle" + std::to_string( m_records.size() + 1 ) );

        m_name = record.name;
        m_placer = nullptr;
        m_items.clear();
        m_pads = json();
        m_iface.m_made.clear();

        std::string why;

        if( aBundle.contains( "river" ) )
        {
            runRiver( aBundle, record );
            m_records.push_back( record );
            return;
        }

        try
        {
          if( aBundle.contains( "reopen" ) )
          {
            PCB_BRAID* braid = findBraid( aBundle["reopen"] );

            if( !braid )
            {
                why = "no braid " + aBundle["reopen"].dump();
            }
            else
            {
                if( !aBundle.contains( "name" ) )
                    record.name = m_name = utf8( braid->GetName() ) + "-edit";

                reopen( braid, why );
            }

            if( !why.empty() )
            {
                record.failed = true;
                record.why = why;
                m_records.push_back( record );
                return;
            }
          }
          else
          {
            m_pads = aBundle.at( "pads" );
            m_items = findPads( m_pads, why );

            if( m_items.empty() && why.empty() )
                why = "no pads found";

            m_front = F_Cu;

            if( aBundle.contains( "layer" ) )
            {
                m_front = layerByName( aBundle["layer"].get<std::string>() );

                if( m_front == UNDEFINED_LAYER && why.empty() )
                    why = "no copper layer " + aBundle["layer"].get<std::string>();
            }

            m_pair.reset();

            if( aBundle.contains( "layer_pair" ) )
            {
                PCB_LAYER_ID a = layerByName( aBundle["layer_pair"].at( 0 ).get<std::string>() );
                PCB_LAYER_ID b = layerByName( aBundle["layer_pair"].at( 1 ).get<std::string>() );

                if( ( a == UNDEFINED_LAYER || b == UNDEFINED_LAYER ) && why.empty() )
                    why = "the layer pair names a layer the board does not have";
                else
                    m_pair = std::make_pair( a, b );
            }

            if( !why.empty() )
            {
                record.failed = true;
                record.why = why;
                m_records.push_back( record );
                return;
            }
          }

            int index = 0;

            for( const json& step : aBundle.at( "steps" ) )
            {
                json result = { { "index", index }, { "step", step } };

                using CLOCK = std::chrono::steady_clock;

                // BRAID_PROFILE in the environment: where each step's rebuilds went
                static const bool profile = std::getenv( "BRAID_PROFILE" ) != nullptr;

                if( profile )
                {
                    PNS::BRAID_BUNDLE::SetProfiling( true );
                    PNS::BRAID_BUNDLE::ResetProfile();
                }

                CLOCK::time_point t0 = CLOCK::now();
                std::string       stepWhy;
                bool              ok = true;

                // After an accept the bundle is in the board: the board's steps still run, the
                // bundle's are passed over, and the result says so
                if( record.accepted && !isBoardStep( step ) )
                    result["skipped"] = "the bundle is accepted: after an accept only the board's "
                                        "steps (drc, unfill_zones, delete) run";
                else
                    ok = runStep( step, result, stepWhy, record );

                result["ok"] = ok;
                result["ms"] = std::chrono::duration<double, std::milli>( CLOCK::now() - t0 ).count();

                if( profile )
                    result["profile"] = PNS::BRAID_BUNDLE::ProfileText();

                if( !ok )
                    result["why"] = stepWhy;

                record.steps.push_back( result );
                BOOST_TEST_MESSAGE( "BraidDrive " << m_name << " step " << index << " "
                                    << step.dump() << ": "
                                    << ( !ok                          ? "FAILED: " + stepWhy
                                         : result.contains( "skipped" ) ? std::string( "skipped (accepted)" )
                                         : result.contains( "warning" )
                                                 ? "ok, but " + result["warning"].get<std::string>()
                                                 : std::string( "ok" ) ) );

                if( !ok )
                {
                    record.failed = true;
                    record.why = "step " + std::to_string( index ) + ": " + stepWhy;

                    if( m_placer && m_placer->Bundle() )
                        snapshot( m_name + "-failed", index, &result );

                    break;
                }

                index++;
            }
        }
        catch( const std::exception& e )
        {
            record.failed = true;
            record.why = std::string( "malformed job: " ) + e.what();
            fail( "bundle " + m_name + ": " + record.why );
        }

        // Whatever is left in hand is dropped
        if( m_router.RoutingInProgress() )
        {
            m_router.AbortPlacement();
            m_router.StopRouting();
        }

        m_placer = nullptr;

        // A braid edited again and not accepted keeps its copper: back in the world
        if( m_reopen )
        {
            m_reopen = nullptr;
            boardChanged();
        }

        m_records.push_back( record );
    }

    /**
     * A river (BRAID_RIVER_DRIVE): built and added to the board as loose copper at once, the
     * result as its first step (and <name>-river.json); the bundle's steps then are the
     * board's (drc).
     */
    void runRiver( const json& aBundle, BUNDLE_RECORD& aRecord )
    {
        try
        {
            json        result = { { "index", 0 }, { "step", "river" } };
            std::string why;

            using CLOCK = std::chrono::steady_clock;
            CLOCK::time_point t0 = CLOCK::now();

            const bool ok = BRAID_RIVER_DRIVE::Run( m_board.get(), aBundle.at( "river" ), result,
                                                    m_accepted, why, &m_router );

            result["ok"] = ok;
            result["ms"] = std::chrono::duration<double, std::milli>( CLOCK::now() - t0 ).count();

            if( !ok )
                result["why"] = why;

            m_router.SyncWorld();
            m_items.clear();

            std::ofstream( m_outDir / ( m_name + "-river.json" ) ) << result.dump( 2 ) << "\n";

            // The status keeps the summary; the nets and the profile are in the river's file
            json brief = result;
            brief.erase( "nets" );
            brief.erase( "profile" );
            aRecord.steps.push_back( brief );

            BOOST_TEST_MESSAGE( "BraidDrive " << m_name << " river: "
                                << ( ok ? result["plan"].get<std::string>() : "FAILED: " + why ) );

            if( !ok )
            {
                aRecord.failed = true;
                aRecord.why = why;
                return;
            }

            aRecord.accepted = true;

            if( result.contains( "summary" ) )
            {
                aRecord.vias = result["summary"].value( "vias", 0 );
                aRecord.tracks = result["summary"].value( "tracks", 0 )
                                 + result["summary"].value( "arcs", 0 );
            }

            int index = 1;

            for( const json& step : aBundle.value( "steps", json::array() ) )
            {
                json        r = { { "index", index }, { "step", step } };
                std::string stepWhy;
                bool        stepOk = true;
                CLOCK::time_point t1 = CLOCK::now();

                if( !isBoardStep( step ) )
                    r["skipped"] = "a river's steps are the board's (drc, ...)";
                else
                    stepOk = runStep( step, r, stepWhy, aRecord );

                r["ok"] = stepOk;
                r["ms"] = std::chrono::duration<double, std::milli>( CLOCK::now() - t1 ).count();

                if( !stepOk )
                    r["why"] = stepWhy;

                aRecord.steps.push_back( r );
                BOOST_TEST_MESSAGE( "BraidDrive " << m_name << " step " << index << " "
                                    << step.dump() << ": " << ( stepOk ? "ok" : "FAILED: " + stepWhy ) );
                index++;
            }
        }
        catch( const std::exception& e )
        {
            aRecord.failed = true;
            aRecord.why = std::string( "malformed job: " ) + e.what();
            fail( "bundle " + m_name + ": " + aRecord.why );
        }
    }

    /// A step on the board itself, which runs with or without a bundle in hand.
    static bool isBoardStep( const json& aStep )
    {
        if( !aStep.is_object() || aStep.size() != 1 )
            return false;

        const std::string op = aStep.begin().key();
        return op == "drc" || op == "unfill_zones" || op == "delete" || op == "regenerate"
               || op == "pad_net" || op == "move_footprint";
    }

    /// Start the placement and draw aSpine: click its vertices, finish, edit.
    bool draw( const std::vector<VECTOR2I>& aSpine, std::string& aWhy )
    {
        PNS::SIZES_SETTINGS sizes( m_router.Sizes() );

        // The pads as the router's world holds them now: a board step before this one (unfill,
        // delete) synced the world again, which freed the items found at the bundle's start
        m_items = findPads( m_pads, aWhy );

        if( m_items.empty() )
        {
            if( aWhy.empty() )
                aWhy = "no pads found";

            return false;
        }

        m_iface.SetStartLayerFromPCBNew( m_front );

        if( !m_iface.ImportSizes( sizes, m_items[0], nullptr, aSpine.front() ) )
        {
            aWhy = "the router could not work out the track and via sizes";
            return false;
        }

        // The router's sizes hold the last bundle's pair: a bundle naming none has none
        sizes.ClearLayerPairs();

        if( m_pair )
        {
            sizes.AddLayerPair( m_iface.GetPNSLayerFromBoardLayer( m_pair->first ),
                                m_iface.GetPNSLayerFromBoardLayer( m_pair->second ) );
        }

        m_router.UpdateSizes( sizes );

        if( !m_router.StartRouting( aSpine.front(), nullptr,
                                    m_iface.GetPNSLayerFromBoardLayer( m_front ) ) )
        {
            aWhy = "the router did not start: " + utf8( m_router.FailureReason() );
            return false;
        }

        m_placer = dynamic_cast<PNS::BRAID_PLACER*>( m_router.Placer() );

        if( !m_placer )
        {
            aWhy = "the router is not in braid mode";
            return false;
        }

        m_placer->SetBundlePads( m_items );

        if( !m_placer->IsBundle() )
        {
            aWhy = "none of the pads has a net of its own";
            return false;
        }

        for( size_t i = 1; i < aSpine.size(); i++ )
        {
            m_router.Move( aSpine[i], nullptr );
            m_router.FixRoute( aSpine[i], nullptr, false, false );
        }

        // Finishing the drawing starts editing; it commits nothing
        m_router.FixRoute( aSpine.back(), nullptr, true, false );

        if( !m_placer->IsEditing() )
        {
            aWhy = "editing did not begin: the spine gives no bundle";
            return false;
        }

        return true;
    }

    bool runStep( const json& aStep, json& aResult, std::string& aWhy, BUNDLE_RECORD& aRecord )
    {
        if( !aStep.is_object() || aStep.size() != 1 )
            throw MALFORMED( "a step is an object with one key: " + aStep.dump() );

        const std::string op = aStep.begin().key();
        const json&       arg = aStep.begin().value();

        if( op == "spine" )
        {
            std::vector<VECTOR2I> spine;

            for( const json& p : arg )
                spine.push_back( fromMm( p.at( 0 ).get<double>(), p.at( 1 ).get<double>() ) );

            if( spine.size() < 2 )
            {
                aWhy = "a spine needs at least two vertices";
                return false;
            }

            if( !m_placer )
            {
                if( !draw( spine, aWhy ) )
                    return false;

                // The front layer goes where the start pads are: say so when that is not the
                // layer the job asked for
                const PCB_LAYER_ID used =
                        m_iface.GetBoardLayerFromPNSLayer( m_placer->BundleLayers().m_front );

                aResult["layer"] = utf8( LSET::Name( used ) );

                if( used != m_front )
                {
                    aResult["note"] = "the start pads are on " + utf8( LSET::Name( used ) )
                                      + ", not " + utf8( LSET::Name( m_front ) )
                                      + ": the bundle starts there";
                }

                return true;
            }

            if( !m_placer->SetSpine( spine ) )
            {
                aWhy = "the spine was not taken";
                return false;
            }

            return true;
        }

        // The board as a designer would ready it, before a bundle is drawn (or after one is
        // accepted); DRC of the board as it is, any time (a bundle in hand is not in it)
        if( op == "unfill_zones" || op == "delete" || op == "regenerate" || op == "pad_net"
            || op == "move_footprint" )
        {
            if( m_placer )
            {
                aWhy = op + " changes the board: it goes before the bundle's \"spine\" step";
                return false;
            }

            if( op == "regenerate" )
                return regenerate( arg, aResult, aWhy );

            if( op == "pad_net" )
                return padNet( arg, aResult, aWhy );

            if( op == "move_footprint" )
                return moveFootprint( arg, aResult, aWhy );

            return op == "delete" ? deleteItems( arg, aResult, aWhy ) : unfillZones( aResult );
        }

        if( op == "drc" )
        {
            bool refill = false;

            if( arg.is_object() )
                refill = arg.value( "refill_zones", false );
            else if( !arg.is_boolean() )
                throw MALFORMED( "drc is true or {\"refill_zones\": true}" );

            if( refill )
                refillZones( aResult );

            return drc( aResult );
        }

        if( op != "snapshot" && op != "accept" && ( !m_placer || !m_placer->IsEditing() ) )
        {
            aWhy = "no bundle in hand: a \"spine\" step comes first";
            return false;
        }

        if( op == "snapshot" )
        {
            if( !m_placer || !m_placer->Bundle() )
            {
                aWhy = "no bundle to take a snapshot of";
                return false;
            }

            snapshot( arg.get<std::string>(), (int) aRecord.steps.size(), nullptr );
            aResult["files"] = { arg.get<std::string>() + ".json", arg.get<std::string>() + ".svg" };
            return true;
        }

        if( op == "move" )
        {
            const int index = arg.at( 0 ).get<int>();

            if( index < 0 || index >= (int) m_placer->Spine().size() )
            {
                aWhy = "no spine vertex " + std::to_string( index ) + " (there are "
                       + std::to_string( m_placer->Spine().size() ) + ")";
                return false;
            }

            if( !m_placer->MoveSpineVertex( index, fromMm( arg.at( 1 ).get<double>(),
                                                           arg.at( 2 ).get<double>() ) ) )
            {
                aWhy = "the vertex was not moved";
                return false;
            }

            return true;
        }

        if( op == "insert" )
        {
            const double reach = arg.size() > 2 ? arg.at( 2 ).get<double>() : 2.0;
            const int    index = m_placer->InsertSpineVertex(
                    fromMm( arg.at( 0 ).get<double>(), arg.at( 1 ).get<double>() ),
                    pcbIUScale.mmToIU( reach ) );

            if( index < 0 )
            {
                aWhy = "the point is not within " + std::to_string( reach ) + " mm of the spine "
                       "or the bundle";
                return false;
            }

            aResult["vertex"] = index;
            aResult["at"] = pointJson( m_placer->Spine()[index] );
            return true;
        }

        if( op == "remove" )
        {
            const int index = arg.get<int>();

            if( !m_placer->RemoveSpineVertex( index ) )
            {
                aWhy = "vertex " + std::to_string( index ) + " was not removed (there are "
                       + std::to_string( m_placer->Spine().size() )
                       + "; a spine keeps at least two)";
                return false;
            }

            return true;
        }

        if( op == "nudge" )
        {
            const int    stage = arg.at( 0 ).get<int>();
            const double mm = arg.at( 1 ).get<double>();

            if( !m_placer->NudgeStage( stage - 1, pcbIUScale.mmToIU( mm ) ) )
            {
                aWhy = "no stage " + std::to_string( stage ) + " (stages are numbered from 1; "
                       "there are " + std::to_string( m_placer->Bundle()
                                                      ? m_placer->Bundle()->Windows().size()
                                                      : 0 ) + ")";
                return false;
            }

            aResult["nudged_mm"] = toMm( m_placer->Bundle()->StageNudge( stage - 1 ) );
            aResult["asked_mm"] = mm;

            // (hero finding 1) A nudge that lands short says what stopped it
            for( const PNS::BRAID_BUNDLE::NUDGE_NOTE& note : m_placer->Bundle()->NudgeNotes() )
            {
                if( note.m_stage != stage - 1 )
                    continue;

                if( note.m_stop != PNS::BRAID_BUNDLE::NUDGE_STOP::NONE )
                {
                    aResult["stopped_by"] = PNS::BRAID_BUNDLE::NudgeStopWords( note.m_stop );
                    aResult["warning"] = "stage " + std::to_string( stage ) + " moved "
                                         + mmText( toMm( note.m_got ) ) + " mm (" + mmText( mm )
                                         + " asked); in the way: "
                                         + aResult["stopped_by"].get<std::string>();
                }

                aResult["squeezed"] = note.m_squeezed;
            }

            if( mm != 0.0 && !aResult.contains( "warning" ) && !aResult.contains( "squeezed" ) )
                aResult["warning"] = "stage " + std::to_string( stage ) + " did not move: the "
                                     "bundle has no stage windows to nudge as laid out";

            return true;
        }

        if( op == "regroup" )
            return regroup( arg, aResult, aWhy );

        if( op == "lane_gap" )
        {
            if( !m_placer->SetLaneGap( pcbIUScale.mmToIU( arg.get<double>() ) ) )
                aResult["note"] = "no change";

            return true;
        }

        // The sizes: each one edit step, raised to the rules' minimum (the result says what
        // is used)
        if( op == "track_width" || op == "via_diameter" || op == "via_drill" )
        {
            const int asked = pcbIUScale.mmToIU( arg.get<double>() );
            bool      changed = op == "track_width"    ? m_placer->SetTrackWidth( asked )
                                : op == "via_diameter" ? m_placer->SetViaDiameter( asked )
                                                       : m_placer->SetViaDrill( asked );

            if( !changed )
                aResult["note"] = "no change";

            aResult["used_mm"] = toMm( op == "track_width"    ? m_placer->TrackWidth()
                                       : op == "via_diameter" ? m_placer->ViaDiameter()
                                                              : m_placer->ViaDrill() );
            return true;
        }

        if( op == "ramp_slope" )
        {
            if( !arg.is_number() || arg.get<double>() <= 0.0 )
            {
                aWhy = "a ramp slope is a positive number (rise over run; 1 is 45 degrees)";
                return false;
            }

            if( !m_placer->SetRampSlope( arg.get<double>() ) )
                aResult["note"] = "no change";

            aResult["used"] = m_placer->RampSlope();
            return true;
        }

        if( op == "uniform_pitch" )
        {
            if( !m_placer->SetUniformPitch( arg.get<bool>() ) )
                aResult["note"] = "no change";

            return true;
        }

        // (hero finding 7) Accept commits the nets left out too, as dead-end stubs
        if( op == "commit_left_out" )
        {
            if( m_placer->CommitLeftOut() == arg.get<bool>() )
                aResult["note"] = "no change";

            m_placer->SetCommitLeftOut( arg.get<bool>() );
            return true;
        }

        // Through vias only: true, false, or "board" (as the board: on when it has no blind or
        // buried via)
        if( op == "through_vias_only" )
        {
            std::optional<bool> only;

            if( arg.is_boolean() )
                only = arg.get<bool>();
            else if( !arg.is_string() || arg.get<std::string>() != "board" )
                throw MALFORMED( "through_vias_only is true, false or \"board\"" );

            if( !m_placer->SetThroughViasOnly( only ) )
                aResult["note"] = "no change";

            aResult["used"] = m_placer->ThroughViasOnly();
            return true;
        }

        // The bundle's shape: bends, crossings and fans, each one edit step
        if( op == "min_bend_radius" || op == "crossing_lead" || op == "fan_min_radius"
            || op == "fan_pad_run" )
        {
            if( !arg.is_number() || arg.get<double>() < 0.0 )
            {
                aWhy = op + " is a length in mm, 0 or more";
                return false;
            }

            const int asked = pcbIUScale.mmToIU( arg.get<double>() );
            bool      changed = op == "min_bend_radius" ? m_placer->SetMinBendRadius( asked )
                                : op == "crossing_lead" ? m_placer->SetCrossingLead( asked )
                                : op == "fan_min_radius" ? m_placer->SetFanMinRadius( asked )
                                                         : m_placer->SetFanPadRun( asked );

            if( !changed )
                aResult["note"] = "no change";

            if( op == "min_bend_radius" )
                aResult["used_mm"] = m_placer->Bundle() ? m_placer->Bundle()->CornerRadius() / 1e6
                                                        : 0.0;
            else if( op == "fan_min_radius" )
                aResult["used_mm"] = toMm( m_placer->FanMinRadius() );

            return true;
        }

        if( op == "crossing_slope" || op == "fan_stagger" || op == "fan_handle" )
        {
            if( !arg.is_number() || ( op == "crossing_slope" && arg.get<double>() <= 0.0 ) )
            {
                aWhy = op + " is a number" + ( op == "crossing_slope" ? " above 0" : "" );
                return false;
            }

            const double asked = arg.get<double>();
            bool         changed = op == "crossing_slope" ? m_placer->SetCrossingSlope( asked )
                                   : op == "fan_stagger"  ? m_placer->SetFanStagger( asked )
                                                          : m_placer->SetFanHandle( asked );

            if( !changed )
                aResult["note"] = "no change";

            aResult["used"] = op == "crossing_slope" ? m_placer->CrossingSlope()
                              : op == "fan_stagger"  ? m_placer->FanParams().m_deltaStagger
                                                     : m_placer->FanParams().m_handle;
            return true;
        }

        if( op == "fan_style" )
        {
            const std::string style = arg.is_string() ? arg.get<std::string>() : std::string();

            if( style != "curved" && style != "45" )
            {
                aWhy = "a fan style is \"curved\" or \"45\"";
                return false;
            }

            if( !m_placer->SetFanStyle( style == "45" ? PNS::BRAID_FAN_PARAMS::STYLE::STAIRCASE
                                                      : PNS::BRAID_FAN_PARAMS::STYLE::CURVED ) )
            {
                aResult["note"] = "no change";
            }

            return true;
        }

        if( op == "other_layer" )
        {
            PCB_LAYER_ID layer = layerByName( arg.get<std::string>() );

            if( layer == UNDEFINED_LAYER )
            {
                aWhy = "no copper layer " + arg.get<std::string>() + " on this board";
                return false;
            }

            const int pns = m_iface.GetPNSLayerFromBoardLayer( layer );

            if( pns == m_placer->BundleLayers().m_other )
            {
                aResult["note"] = "already the other layer";
                return true;
            }

            if( !m_placer->SetOtherLayer( pns ) )
            {
                aWhy = arg.get<std::string>() + " is the front layer";
                return false;
            }

            return true;
        }

        // One layer change of the whole bundle: at mm along the bundle's rounded spine, to the
        // bundle's other layer (the only one it can change to), or "none"
        if( op == "layer_change" )
        {
            if( arg.is_string() && arg.get<std::string>() == "none" )
            {
                if( !m_placer->SetLayerChange( std::nullopt ) )
                    aResult["note"] = "no change";

                return true;
            }

            if( !arg.is_object() || !arg.contains( "at" ) || !arg["at"].is_number() )
            {
                aWhy = "layer_change is {\"at\": mm, \"to\": layer} or \"none\"";
                return false;
            }

            if( arg.contains( "to" ) )
            {
                PCB_LAYER_ID layer = layerByName( arg["to"].get<std::string>() );

                if( layer == UNDEFINED_LAYER
                    || m_iface.GetPNSLayerFromBoardLayer( layer ) != m_placer->BundleLayers().m_other )
                {
                    aWhy = "a layer change goes to the bundle's other layer; set other_layer first";
                    return false;
                }
            }

            if( !m_placer->SetLayerChange( pcbIUScale.mmToIU( arg["at"].get<double>() ) ) )
                aResult["note"] = "no change";

            if( const PNS::BRAID_BUNDLE* bundle = m_placer->Bundle(); bundle && bundle->LayerChange() )
                aResult["s_mm"] = toMm( *bundle->LayerChange() );

            return true;
        }

        // The copper as arcs and lines, or as chords (BRAID_FAN_PARAMS::m_arcs)
        if( op == "arcs" )
        {
            if( !arg.is_boolean() )
            {
                aWhy = "arcs is true or false";
                return false;
            }

            if( m_placer->FanParams().m_arcs == arg.get<bool>() )
                aResult["note"] = "no change";

            m_placer->SetArcs( arg.get<bool>() );
            return true;
        }

        // The via fan (BRAID_FAN_PARAMS::m_viaFan): on or off
        if( op == "via_fan" )
        {
            if( !arg.is_boolean() )
            {
                aWhy = "via_fan is true or false";
                return false;
            }

            PNS::BRAID_FAN_PARAMS fan = m_placer->FanParams();

            if( fan.m_viaFan == arg.get<bool>() )
                aResult["note"] = "no change";

            fan.m_viaFan = arg.get<bool>();
            m_placer->SetFanParams( fan );
            return true;
        }

        // Peel-offs: on or off, the narrowing, the peel length, and one net's exit
        if( op == "peel_offs" )
        {
            if( !arg.is_boolean() )
            {
                aWhy = "peel_offs is true or false";
                return false;
            }

            if( !m_placer->SetPeelOffs( arg.get<bool>() ) )
                aResult["note"] = "no change";

            return true;
        }

        if( op == "narrowing" )
        {
            const std::string kind = arg.is_string() ? arg.get<std::string>() : std::string();

            if( kind != "far_edge" && kind != "fixed" )
            {
                aWhy = "narrowing is \"far_edge\" or \"fixed\"";
                return false;
            }

            if( !m_placer->SetNarrowing( kind == "fixed" ? PNS::BRAID_PLACER::NARROWING::FIXED
                                                          : PNS::BRAID_PLACER::NARROWING::FAR_EDGE ) )
            {
                aResult["note"] = "no change";
            }

            return true;
        }

        if( op == "peel_length" )
        {
            if( !arg.is_number() || arg.get<double>() < 0.0 )
            {
                aWhy = "peel_length is a length in mm, 0 or more";
                return false;
            }

            if( !m_placer->SetPeelLength( pcbIUScale.mmToIU( arg.get<double>() ) ) )
                aResult["note"] = "no change";

            aResult["used_mm"] = toMm( m_placer->PeelLength() );
            return true;
        }

        if( op == "exit" )
        {
            if( !arg.is_object() || !arg.contains( "net" ) || !arg.contains( "at" ) )
                throw MALFORMED( "exit needs {\"net\": name, \"at\": mm | \"end\" | \"auto\"}" );

            const std::string name = arg["net"].get<std::string>();
            PNS::NET_HANDLE   net = netByName( name );

            if( !net )
            {
                aWhy = "no bundle net " + name;
                return false;
            }

            const json& at = arg["at"];
            bool        changed = false;

            if( at.is_number() )
            {
                changed = m_placer->SetExit( net, PNS::BRAID_PLACER::EXIT_AT::ALONG,
                                             pcbIUScale.mmToIU( at.get<double>() ) );
            }
            else if( at.is_string() && ( at.get<std::string>() == "end" || at.get<std::string>() == "auto" ) )
            {
                changed = m_placer->SetExit( net, at.get<std::string>() == "end"
                                                          ? PNS::BRAID_PLACER::EXIT_AT::END
                                                          : PNS::BRAID_PLACER::EXIT_AT::AUTO );
            }
            else
            {
                aWhy = "exit at is a length in mm along the spine, \"end\" or \"auto\"";
                return false;
            }

            if( !changed )
                aResult["note"] = "no change";

            // Where it went
            const PNS::BRAID_BUNDLE* bundle = m_placer->Bundle();
            int                      index = -1;

            for( int i = 0; i < (int) m_placer->BundleNets().size(); i++ )
            {
                if( m_placer->BundleNets()[i] == net )
                    index = i;
            }

            const PNS::BRAID_BUNDLE::EXIT* exit = bundle ? bundle->ExitOf( index ) : nullptr;

            if( exit )
                aResult["s_mm"] = toMm( exit->m_s );
            else
                aResult["at"] = "end";

            // (hero finding 12) An exit that lands far from where it was asked says so, and why
            if( at.is_number() && bundle )
            {
                const double asked = at.get<double>();

                if( !exit )
                {
                    aResult["warning"] = "the exit asked at " + mmText( asked )
                                         + " mm is not taken: the net rides to the end";
                }
                else if( std::abs( toMm( exit->m_s ) - asked ) > 0.5 )
                {
                    std::vector<std::string> why;
                    const double             s = pcbIUScale.mmToIU( asked );
                    const double             peel = bundle->PeelLength();

                    // The nets outside it on its side leave first, a peel length apart
                    std::string outside;

                    for( const PNS::BRAID_BUNDLE::EXIT& e : bundle->Exits() )
                    {
                        if( e.m_side == exit->m_side && e.m_rank < exit->m_rank
                            && e.m_s + peel > s )
                        {
                            outside += ( outside.empty() ? "" : ", " )
                                       + netName( m_placer->BundleNets()[e.m_net] ) + " at "
                                       + mmText( toMm( e.m_s ) ) + " mm";
                        }
                    }

                    if( !outside.empty() )
                    {
                        why.push_back( "the nets outside it on its side leave first, a peel length ("
                                       + mmText( toMm( peel ) ) + " mm) apart: " + outside );
                    }

                    // On the inside of a turn there: it is held in by the lanes outside it
                    if( s > 0.0 && s < bundle->Length() )
                    {
                        const double   d = std::min( 2.0 * peel, bundle->Length() / 4.0 );
                        const VECTOR2D a( bundle->PointAt( std::max( 0.0, s - d ) ) );
                        const VECTOR2D b( bundle->PointAt( s ) );
                        const VECTOR2D c( bundle->PointAt( std::min( bundle->Length(), s + d ) ) );
                        const VECTOR2D bend = ( c - b ).Resize( 1.0 ) - ( b - a ).Resize( 1.0 );
                        const VECTOR2D lane = VECTOR2D( bundle->LanePoint( index, s ) ) - b;

                        if( bend.EuclideanNorm() > 0.2 && lane.Dot( bend ) > 0.0 )
                            why.push_back( "the net is on the inside of the turn there" );
                    }

                    // Its stage: it crosses before it leaves
                    for( const PNS::BRAID_BUNDLE::WINDOW& w : bundle->Windows() )
                    {
                        if( bundle->Plan() && w.m_s1 > s && w.m_stage < bundle->Plan()->StageCount() )
                        {
                            for( int n : bundle->Plan()->StageNets( w.m_stage ) )
                            {
                                if( n == index )
                                {
                                    why.push_back( "it crosses in stage " + std::to_string( w.m_stage + 1 )
                                                   + ", which ends at " + mmText( toMm( w.m_s1 ) )
                                                   + " mm" );
                                }
                            }
                        }
                    }

                    if( s < bundle->Runway() + peel )
                        why.push_back( "the body keeps a runway at its start" );

                    if( why.empty() )
                        why.push_back( "its side's order, its crossing and the spine's ends allow no nearer spot" );

                    std::string words;

                    for( const std::string& w : why )
                        words += ( words.empty() ? "" : "; " ) + w;

                    aResult["exit_why"] = words;
                    aResult["warning"] = netName( net ) + "'s exit landed at "
                                         + mmText( toMm( exit->m_s ) ) + " mm (" + mmText( asked )
                                         + " asked): " + words;
                }
            }

            return true;
        }

        if( op == "undo" || op == "redo" )
        {
            const int count = arg.is_number() ? arg.get<int>() : 1;

            for( int k = 0; k < count; k++ )
            {
                if( !( op == "undo" ? m_placer->UndoEdit() : m_placer->RedoEdit() ) )
                {
                    aWhy = "nothing to " + op + " after " + std::to_string( k ) + " of "
                           + std::to_string( count );
                    return false;
                }
            }

            // What an undo of a layer change shows: the change asked for after the step
            if( m_placer->LayerChangeAsked() )
                aResult["layer_change_mm"] = toMm( KiROUND( *m_placer->LayerChangeAsked() ) );
            else
                aResult["layer_change_mm"] = nullptr;

            return true;
        }

        if( op == "accept" )
        {
            const bool asBraid = !( arg.is_object() && !arg.value( "generator", true ) );
            return accept( aResult, aWhy, aRecord, asBraid );
        }

        throw MALFORMED( "unknown step \"" + op + "\"" );
    }

    bool regroup( const json& aArg, json& aResult, std::string& aWhy )
    {
        const std::string name = aArg.at( "net" ).get<std::string>();
        PNS::NET_HANDLE   net = netByName( name );

        if( !net )
        {
            aWhy = "no bundle net " + name;
            return false;
        }

        if( !m_placer->BeginRegroup( net ) )
        {
            aWhy = "the bundle cannot be regrouped as it is (stale, or no plan)";
            return false;
        }

        const std::vector<PNS::BRAID_PLACER::REGROUP_OPTION>& options = m_placer->RegroupOptions();
        int                                                   choice = -1;

        if( aArg.contains( "option" ) )
        {
            choice = aArg["option"].get<int>();
        }
        else
        {
            using KIND = PNS::BRAID_PLAN::REGROUP_KIND;

            const std::string to = aArg.at( "to" ).get<std::string>();
            std::optional<KIND> kind;
            int                 stage = -1;

            if( to == "current" )
                kind = KIND::CURRENT;
            else if( to == "alone" )
                kind = KIND::ALONE;
            else if( to == "front" || to == "surface" )
                kind = KIND::SURFACE;
            else if( to.rfind( "stage ", 0 ) == 0 )
                stage = std::atoi( to.c_str() + 6 ) - 1;

            for( int i = 0; i < (int) options.size() && choice < 0; i++ )
            {
                const PNS::BRAID_PLACER::REGROUP_OPTION& o = options[i];

                if( kind && o.m_regroup.m_kind == *kind )
                    choice = i;

                // A stage: joining it, or the net's own (as it is)
                if( stage >= 0 && o.m_stage == stage
                    && ( o.m_regroup.m_kind == KIND::JOIN || o.m_regroup.m_kind == KIND::CURRENT ) )
                {
                    choice = i;
                }
            }

            if( !kind && stage < 0 )
            {
                m_placer->EndRegroup( false );
                aWhy = "\"to\" is \"stage N\", \"alone\", \"front\" or \"current\", not \"" + to
                       + "\"";
                return false;
            }
        }

        json listed = json::array();

        for( int i = 0; i < (int) options.size(); i++ )
            listed.push_back( utf8( m_placer->RegroupWords( i ) ) );

        aResult["options"] = listed;

        if( choice < 0 || choice >= (int) options.size() )
        {
            m_placer->EndRegroup( false );
            aWhy = "no such regrouping of " + name + "; its options are " + listed.dump();
            return false;
        }

        if( !m_placer->ChooseRegroup( choice ) )
        {
            aWhy = "cannot " + utf8( m_placer->RegroupWords( choice ) ) + ": "
                   + utf8( options[choice].m_why );
            m_placer->EndRegroup( false );
            return false;
        }

        aResult["chosen"] = utf8( m_placer->RegroupWords( choice ) );
        m_placer->EndRegroup( true );
        return true;
    }

    bool accept( json& aResult, std::string& aWhy, BUNDLE_RECORD& aRecord, bool aAsBraid )
    {
        if( !m_placer || !m_placer->IsEditing() )
        {
            aWhy = "no bundle in hand";
            return false;
        }

        const wxString refusal = m_placer->CommitRefusal();

        if( !refusal.IsEmpty() )
        {
            aWhy = utf8( refusal );
            return false;
        }

        // Where board.svg names the bundle: the middle of its spine
        const PNS::BRAID_BUNDLE* bundle = m_placer->Bundle();

        aRecord.label = bundle->PointAt( bundle->Length() / 2.0,
                                         -bundle->HalfWidth() - pcbIUScale.mmToIU( 1.5 ) );
        aRecord.hasLabel = true;

        const int commits = m_iface.m_commits;

        // (hero finding 7) What accept commits: the nets that connect; the rest stay ratsnest
        json committed = json::array();
        json leftOut = json::array();

        for( const PNS::BRAID_BUNDLE::RUN& run : bundle->Runs() )
        {
            const std::string net =
                    run.m_net >= 0 && run.m_net < (int) m_placer->BundleNets().size()
                            ? utf8( m_iface.GetNetName( m_placer->BundleNets()[run.m_net] ) )
                            : std::to_string( run.m_net );

            if( m_placer->CommitLeftOut() || m_placer->RunConnects( run ) )
                committed.push_back( net );
            else
                leftOut.push_back( net );
        }

        aResult["committed_nets"] = committed;
        aResult["left_out_nets"] = leftOut;
        aResult["commit_left_out"] = m_placer->CommitLeftOut();

        m_iface.m_made.clear();

        if( !m_router.FixRoute( m_placer->Spine().back(), nullptr, true, false )
            || m_iface.m_commits == commits )
        {
            aWhy = "the router did not commit: " + utf8( m_placer->CommitRefusal() );
            return false;
        }

        // As a braid: its definition from the placer, before the routing stops
        PCB_BRAID* braid = nullptr;

        if( aAsBraid || m_reopen )
        {
            braid = m_reopen ? m_reopen : new PCB_BRAID( m_board.get() );

            if( !m_reopen )
                braid->SetName( wxString::FromUTF8( m_name ) );

            braid->TakeFrom( *m_placer, m_iface, m_board.get() );
        }

        m_router.StopRouting();
        m_placer = nullptr;

        // Edited again: the old copper goes
        if( m_reopen )
            dropCopper( m_reopen );

        // Into the board as real items, and the world synced again: later bundles see them
        std::map<std::string, int>         perLayer;     // by standard layer names
        std::map<std::string, std::string> boardNames;   // the board's own, where it has its own

        for( std::unique_ptr<PCB_TRACK>& item : m_iface.m_made )
        {
            if( item->Type() == PCB_VIA_T )
            {
                aRecord.vias++;
            }
            else
            {
                aRecord.tracks++;
                perLayer[utf8( LSET::Name( item->GetLayer() ) )]++;

                if( m_board->GetLayerName( item->GetLayer() ) != LSET::Name( item->GetLayer() ) )
                {
                    boardNames[utf8( LSET::Name( item->GetLayer() ) )] =
                            utf8( m_board->GetLayerName( item->GetLayer() ) );
                }
            }

            m_accepted.insert( item.get() );

            if( braid )
                braid->AddItem( item.get() );

            m_board->Add( item.release(), ADD_MODE::APPEND, true );
        }

        if( braid && !m_reopen )
        {
            m_board->Add( braid, ADD_MODE::APPEND, true );
            m_braids.push_back( braid );
        }

        m_reopen = nullptr;
        m_iface.m_made.clear();
        m_board->BuildConnectivity();
        m_router.SyncWorld();

        if( braid )
            aResult["braid"] = braidJson( braid );

        aRecord.accepted = true;
        aResult["tracks"] = aRecord.tracks;
        aResult["vias"] = aRecord.vias;
        aResult["tracks_per_layer"] = perLayer;
        aResult["layer_names"] = boardNames;
        return true;
    }

    /// After the board changed outside the router: its connectivity and the router's world.
    /// The world's items are new: the pads found before are gone (draw() finds them again).
    void boardChanged()
    {
        m_board->BuildConnectivity();
        m_router.SyncWorld();
        m_items.clear();
    }

    /// Every copper zone filled again, as before a DRC in pcbnew (stale fills give false
    /// errors).  The router's world holds no fills, so a bundle in hand is not disturbed.
    void refillZones( json& aResult )
    {
        int count = 0;

        for( ZONE* zone : m_board->Zones() )
            count += zone->GetIsRuleArea() ? 0 : 1;

        KI_TEST::FillZones( m_board.get() );
        m_board->BuildConnectivity();
        aResult["refilled_zones"] = count;
    }

    /// {"unfill_zones": true}: every copper zone's fill dropped, as before a refill.
    bool unfillZones( json& aResult )
    {
        int count = 0;

        for( ZONE* zone : m_board->Zones() )
        {
            if( !zone->GetIsRuleArea() && zone->IsFilled() )
            {
                zone->UnFill();
                count++;
            }
        }

        boardChanged();
        aResult["zones"] = count;
        return true;
    }

    /**
     * {"delete": {"via_at": [x, y]}} (the via over the point), {"track_at": [x, y]} (every track
     * over it) or {"net": "GND", "within": [x0, y0, x1, y1]} (the net's vias standing in the
     * box and its tracks lying in it): as a designer clears a corridor.
     */
    bool deleteItems( const json& aArg, json& aResult, std::string& aWhy )
    {
        std::vector<PCB_TRACK*> doomed;

        if( aArg.contains( "via_at" ) || aArg.contains( "track_at" ) )
        {
            const bool     via = aArg.contains( "via_at" );
            const json&    at = via ? aArg["via_at"] : aArg["track_at"];
            const VECTOR2I p = fromMm( at.at( 0 ).get<double>(), at.at( 1 ).get<double>() );

            for( PCB_TRACK* track : m_board->Tracks() )
            {
                if( ( track->Type() == PCB_VIA_T ) == via && track->HitTest( p, 0 ) )
                    doomed.push_back( track );
            }
        }
        else if( aArg.contains( "net" ) && aArg.contains( "within" ) )
        {
            const std::string name = aArg["net"].get<std::string>();
            const json&       box = aArg["within"];
            BOX2I             area = BOX2I::ByCorners(
                    fromMm( box.at( 0 ).get<double>(), box.at( 1 ).get<double>() ),
                    fromMm( box.at( 2 ).get<double>(), box.at( 3 ).get<double>() ) );

            for( PCB_TRACK* track : m_board->Tracks() )
            {
                if( utf8( track->GetNetname() ) != name )
                    continue;

                if( track->Type() == PCB_VIA_T ? area.Contains( track->GetPosition() )
                                               : area.Contains( track->GetStart() )
                                                         && area.Contains( track->GetEnd() ) )
                {
                    doomed.push_back( track );
                }
            }
        }
        else if( aArg.contains( "pad" ) )
        {
            std::string why;
            PAD*        pad = padByName( aArg["pad"].get<std::string>(), why );

            if( !pad )
            {
                aWhy = why;
                return false;
            }

            aResult["deleted"] = json::array( { { { "kind", "pad" },
                                                  { "net", utf8( pad->GetNetname() ) },
                                                  { "at", pointJson( pad->GetPosition() ) } } } );
            pad->GetParentFootprint()->Remove( pad );
            delete pad;
            boardChanged();
            checkBraids( aResult );
            return true;
        }
        else
        {
            throw MALFORMED( "delete takes {\"via_at\": [x, y]}, {\"track_at\": [x, y]}, "
                             "{\"pad\": \"J1.3\"} or "
                             "{\"net\": name, \"within\": [x0, y0, x1, y1]}: " + aArg.dump() );
        }

        if( doomed.empty() )
        {
            aWhy = "nothing to delete there";
            return false;
        }

        json gone = json::array();

        for( PCB_TRACK* track : doomed )
        {
            gone.push_back( { { "kind", track->Type() == PCB_VIA_T ? "via" : "track" },
                              { "net", utf8( track->GetNetname() ) },
                              { "at", pointJson( track->GetPosition() ) } } );
            m_accepted.erase( track );
            m_board->Remove( track );
            delete track;
        }

        boardChanged();
        aResult["deleted"] = gone;
        return true;
    }

    /**
     * {"drc": true}: KiCad's DRC on the board as it is, in process (accepted bundles in it, a
     * bundle in hand not): errors counted by kind, warnings counted, and the errors that touch
     * accepted copper listed.
     */
    bool drc( json& aResult )
    {
        BOARD_DESIGN_SETTINGS&     bds = m_board->GetDesignSettings();
        std::map<std::string, int> errors;
        int                        warnings = 0;
        json                       ours = json::array();

        bds.m_DRCEngine->SetViolationHandler(
                [&]( const std::shared_ptr<DRC_ITEM>& aItem, const VECTOR2I& aPos, int aLayer,
                     const std::function<void( PCB_MARKER* )>& aPathGenerator )
                {
                    const SEVERITY severity = bds.GetSeverity( aItem->GetErrorCode() );

                    if( severity == RPT_SEVERITY_WARNING )
                        warnings++;

                    if( severity != RPT_SEVERITY_ERROR )
                        return;

                    errors[utf8( aItem->GetSettingsKey() )]++;

                    for( const KIID& id : { aItem->GetMainItemID(), aItem->GetAuxItemID() } )
                    {
                        BOARD_ITEM* item = m_board->ResolveItem( id, true );
                        PCB_TRACK*  track = dynamic_cast<PCB_TRACK*>( item );

                        if( track && m_accepted.count( track ) )
                        {
                            ours.push_back( { { "kind", utf8( aItem->GetSettingsKey() ) },
                                              { "words", utf8( aItem->GetErrorMessage( false ) ) },
                                              { "at", pointJson( aPos ) },
                                              { "net", utf8( track->GetNetname() ) } } );
                            break;
                        }
                    }
                } );

        bds.m_DRCEngine->RunTests( EDA_UNITS::MM, true, false );
        bds.m_DRCEngine->ClearViolationHandler();

        int total = 0;

        for( const auto& [key, count] : errors )
            total += count;

        aResult["errors"] = total;
        aResult["by_kind"] = errors;
        aResult["warnings"] = warnings;
        aResult["accepted_copper"] = ours;
        return true;
    }

    // ---- Braids: accepted bundles as generators ----

    /// A braid by name, or by its index (from 0) among those accepted.
    PCB_BRAID* findBraid( const json& aWhich ) const
    {
        if( aWhich.is_number_integer() )
        {
            const int i = aWhich.get<int>();
            return i >= 0 && i < (int) m_braids.size() ? m_braids[i] : nullptr;
        }

        if( aWhich.is_string() )
        {
            for( PCB_BRAID* braid : m_braids )
            {
                if( utf8( braid->GetName() ) == aWhich.get<std::string>() )
                    return braid;
            }
        }

        return nullptr;
    }

    /// A pad named "J1.3" (the first pad of that number).
    PAD* padByName( const std::string& aName, std::string& aWhy ) const
    {
        const size_t dot = aName.find( '.' );
        FOOTPRINT*   fp = dot == std::string::npos
                                  ? nullptr
                                  : m_board->FindFootprintByReference(
                                            wxString::FromUTF8( aName.substr( 0, dot ) ) );

        if( fp )
        {
            for( PAD* pad : fp->Pads() )
            {
                if( utf8( pad->GetNumber() ) == aName.substr( dot + 1 ) )
                    return pad;
            }
        }

        aWhy = "no pad " + aName;
        return nullptr;
    }

    /// Edit aBraid again: the placer editing its definition, its copper out of the world.
    bool reopen( PCB_BRAID* aBraid, std::string& aWhy )
    {
        m_router.SyncWorld();

        wxString why;

        m_placer = aBraid->StartEditing( &m_router, m_iface, m_board.get(), why );

        if( !m_placer )
        {
            aWhy = "the braid cannot be edited: " + utf8( why );
            boardChanged();
            return false;
        }

        m_reopen = aBraid;
        m_front = aBraid->FrontLayer();
        m_pair = std::make_pair( aBraid->FrontLayer(), aBraid->OtherLayer() );
        m_items = m_placer->BundlePadItems();
        return true;
    }

    /// aBraid's copper off the board.
    void dropCopper( PCB_BRAID* aBraid )
    {
        for( BOARD_ITEM* item : aBraid->Copper() )
        {
            aBraid->RemoveItem( item );
            m_accepted.erase( static_cast<PCB_TRACK*>( item ) );
            m_board->Remove( item );
            delete item;
        }
    }

    /**
     * Build aBraid again from its definition (PCB_BRAID::Rebuild()): its copper replaced when it
     * comes out different, kept when the same; kept, and the braid needing attention, when the
     * new bundle is not clean or worse.  True when it was built.
     */
    bool rebuildBraid( PCB_BRAID* aBraid, json& aOut )
    {
        const std::string signature = aBraid->PadSignature( m_board.get() );
        const std::string before = PCB_BRAID::CopperDigest( aBraid->Copper() );
        wxString          why;

        m_iface.m_made.clear();
        m_router.SyncWorld();

        aOut = { { "braid", utf8( aBraid->GetName() ) } };

        if( !aBraid->Rebuild( &m_router, m_iface, m_board.get(), why ) )
        {
            aBraid->SetAttention( why );
            aBraid->SetTried( signature );
            m_iface.m_made.clear();
            boardChanged();
            aOut["rebuilt"] = false;
            aOut["why"] = utf8( why );
            aOut["digest"] = std::to_string(
                    std::hash<std::string>()( PCB_BRAID::CopperDigest( aBraid->Copper() ) ) );
            return false;
        }

        std::vector<BOARD_ITEM*> made;

        for( std::unique_ptr<PCB_TRACK>& item : m_iface.m_made )
            made.push_back( item.get() );

        const bool same = PCB_BRAID::CopperDigest( made ) == before;

        if( same )
        {
            m_iface.m_made.clear();
        }
        else
        {
            dropCopper( aBraid );

            for( std::unique_ptr<PCB_TRACK>& item : m_iface.m_made )
            {
                m_accepted.insert( item.get() );
                aBraid->AddItem( item.get() );
                m_board->Add( item.release(), ADD_MODE::APPEND, true );
            }

            m_iface.m_made.clear();
        }

        boardChanged();
        aOut["rebuilt"] = true;
        aOut["changed"] = !same;
        aOut["digest"] = std::to_string(
                std::hash<std::string>()( PCB_BRAID::CopperDigest( aBraid->Copper() ) ) );
        return true;
    }

    /// What pcbnew does after a change: each braid whose pads changed is built again (or
    /// marked); aResult["braids_checked"] says what happened to each.
    void checkBraids( json& aResult )
    {
        json checked = json::array();

        for( PCB_BRAID* braid : m_braids )
        {
            if( !braid->PadsChanged( m_board.get() ) )
                continue;

            json one;
            rebuildBraid( braid, one );
            checked.push_back( one );
        }

        aResult["braids_checked"] = checked;
    }

    /// {"regenerate": "A" | 0 | "all"}
    bool regenerate( const json& aArg, json& aResult, std::string& aWhy )
    {
        std::vector<PCB_BRAID*> braids;

        if( aArg.is_string() && aArg.get<std::string>() == "all" )
            braids = m_braids;
        else if( PCB_BRAID* braid = findBraid( aArg ) )
            braids.push_back( braid );

        if( braids.empty() )
        {
            aWhy = "no braid " + aArg.dump();
            return false;
        }

        json done = json::array();

        for( PCB_BRAID* braid : braids )
        {
            json one;
            rebuildBraid( braid, one );
            done.push_back( one );
        }

        aResult["regenerated"] = done;
        return true;
    }

    /// {"pad_net": {"pad": "J1.3", "net": "A5"}} or a list of them, all at once (a pin swap).
    bool padNet( const json& aArg, json& aResult, std::string& aWhy )
    {
        std::vector<std::pair<PAD*, NETINFO_ITEM*>> changes;

        for( const json& one : aArg.is_array() ? aArg : json::array( { aArg } ) )
        {
            PAD*          pad = padByName( one.at( "pad" ).get<std::string>(), aWhy );
            NETINFO_ITEM* net = m_board->FindNet( wxString::FromUTF8( one.at( "net" ).get<std::string>() ) );

            if( !pad )
                return false;

            if( !net )
            {
                aWhy = "no net " + one["net"].get<std::string>();
                return false;
            }

            changes.emplace_back( pad, net );
        }

        for( auto& [pad, net] : changes )
            pad->SetNet( net );

        boardChanged();
        checkBraids( aResult );
        return true;
    }

    /// {"move_footprint": {"ref": "J2", "by": [dx, dy]}}
    bool moveFootprint( const json& aArg, json& aResult, std::string& aWhy )
    {
        FOOTPRINT* fp = m_board->FindFootprintByReference(
                wxString::FromUTF8( aArg.at( "ref" ).get<std::string>() ) );

        if( !fp )
        {
            aWhy = "no footprint " + aArg["ref"].get<std::string>();
            return false;
        }

        const json& by = aArg.at( "by" );

        fp->Move( fromMm( by.at( 0 ).get<double>(), by.at( 1 ).get<double>() ) );
        boardChanged();
        checkBraids( aResult );
        return true;
    }

    /// A braid in words for the snapshots: what it holds, its status, which start pads reach
    /// their destinations through copper.
    json braidJson( PCB_BRAID* aBraid )
    {
        int tracks = 0;
        int vias = 0;

        for( BOARD_ITEM* item : aBraid->Copper() )
            ( item->Type() == PCB_VIA_T ? vias : tracks )++;

        json joined = json::array();
        int  reached = 0;

        std::shared_ptr<CONNECTIVITY_DATA> connectivity = m_board->GetConnectivity();

        for( const PCB_BRAID::PAD_REF& ref : aBraid->StartPads() )
        {
            PAD* pad = PCB_BRAID::FindPad( m_board.get(), ref );

            if( !pad )
            {
                joined.push_back( { { "pad", utf8( ref.m_reference + wxS( "." ) + ref.m_number ) },
                                    { "gone", true } } );
                continue;
            }

            PAD* dest = nullptr;

            for( const PCB_BRAID::PAD_REF& d : aBraid->Destinations() )
            {
                PAD* candidate = PCB_BRAID::FindPad( m_board.get(), d );

                if( candidate && candidate->GetNetCode() == pad->GetNetCode() )
                    dest = candidate;
            }

            bool reaches = false;

            // Through copper of the pad's own net (a track of another net touching it is no
            // connection)
            if( dest && connectivity )
            {
                for( BOARD_CONNECTED_ITEM* item : connectivity->GetConnectedItems( pad, EXCLUDE_ZONES ) )
                    reaches |= item == dest;
            }

            reached += reaches ? 1 : 0;

            joined.push_back( { { "pad", utf8( ref.m_reference + wxS( "." ) + ref.m_number ) },
                                { "net", utf8( pad->GetNetname() ) },
                                { "to", dest ? utf8( dest->GetParentFootprint()->GetReference()
                                                     + wxS( "." ) + dest->GetNumber() )
                                             : std::string() },
                                { "reaches", reaches } } );
        }

        json spine = json::array();

        for( const VECTOR2I& p : aBraid->Spine() )
            spine.push_back( pointJson( p ) );

        const std::string digest = PCB_BRAID::CopperDigest( aBraid->Copper() );

        return { { "name", utf8( aBraid->GetName() ) },
                 { "uuid", utf8( aBraid->m_Uuid.AsString() ) },
                 { "members", (int) aBraid->GetItems().size() },
                 { "tracks", tracks },
                 { "vias", vias },
                 { "status", aBraid->NeedsAttention() ? "attention" : "ok" },
                 { "attention", utf8( aBraid->Attention() ) },
                 { "front", utf8( LSET::Name( aBraid->FrontLayer() ) ) },
                 { "other", utf8( LSET::Name( aBraid->OtherLayer() ) ) },
                 { "nets", aBraid->BuiltNets().size() },
                 { "connected", aBraid->ConnectedNets().size() },
                 { "spine", spine },
                 { "digest", std::to_string( std::hash<std::string>()( digest ) ) },
                 { "reached", reached },
                 { "start_pads", joined } };
    }

    json braidsJson()
    {
        json braids = json::array();

        for( PCB_BRAID* braid : m_braids )
            braids.push_back( braidJson( braid ) );

        return braids;
    }

    /// The bundle on show, in full: aName.json and aName.svg (and .png) in the out folder.
    void snapshot( const std::string& aName, int aStep, const json* aFailed )
    {
        PNS::BRAID_PLACER*       placer = m_placer;
        const PNS::BRAID_BUNDLE* bundle = placer->Bundle();
        const auto&              layers = placer->BundleLayers();
        const auto&              nets = placer->BundleNets();
        json                     out;

        auto name =
                [&]( int aNet ) -> std::string
                {
                    return aNet >= 0 && aNet < (int) nets.size() ? netName( nets[aNet] )
                                                                 : "#" + std::to_string( aNet );
                };

        out["name"] = aName;
        out["bundle"] = m_name;
        out["step"] = aStep;
        out["braids"] = braidsJson();

        if( aFailed )
            out["failed_step"] = *aFailed;

        // Every status line as the tool shows it (collisions counted)
        json status = json::array();

        for( const auto& [label, text] : placer->Status( true ) )
            status.push_back( { { "label", utf8( label ) }, { "text", utf8( text ) } } );

        out["status"] = status;

        const wxString refusal = placer->CommitRefusal();
        out["accept"] = { { "refused", !refusal.IsEmpty() }, { "why", utf8( refusal ) } };
        out["editing"] = placer->IsEditing();
        out["stale"] = placer->IsBundleStale();
        out["fits"] = bundle->Fits();
        out["undo_steps"] = placer->UndoSteps();
        out["redo_steps"] = placer->RedoSteps();

        json netList = json::array();

        for( PNS::NET_HANDLE net : nets )
            netList.push_back( netName( net ) );

        out["nets"] = netList;

        // The copper's pieces: arcs and straight segments, the body's and the fans' apart
        int arcs = 0;
        int lines = 0;
        int bodyPieces = 0;
        int fanPieces = 0;

        for( const PNS::BRAID_BUNDLE::RUN& run : bundle->Runs() )
        {
            for( const PNS::BRAID_BUNDLE::PIECE& piece : run.m_pieces )
            {
                if( piece.m_kind != PNS::BRAID_BUNDLE::PIECE_KIND::TRACK )
                    continue;

                const int n = piece.m_line.ShapeCount();

                arcs += (int) piece.m_line.ArcCount();
                lines += n - (int) piece.m_line.ArcCount();
                ( piece.m_fan ? fanPieces : bodyPieces ) += n;
            }
        }

        out["copper"] = { { "arcs", arcs },
                          { "segments", lines },
                          { "body_pieces", bodyPieces },
                          { "fan_pieces", fanPieces },
                          { "pieces_per_net", bundle->Runs().empty()
                                                      ? 0.0
                                                      : ( arcs + lines )
                                                                / (double) bundle->Runs().size() } };

        out["counts"] = { { "nets", (int) bundle->Runs().size() },
                          { "vias", bundle->ViaCount() },
                          { "stages", (int) bundle->Windows().size() },
                          { "detours", (int) bundle->Deflections().size() },
                          { "underpasses", (int) bundle->Underpasses().size() },
                          { "left_out", (int) bundle->FanGaps().size() },
                          { "left_out_nets", (int) [&]()
                                                    {
                                                        std::set<int> outNets;

                                                        for( const auto& gap : bundle->FanGaps() )
                                                            outNets.insert( gap.m_net );

                                                        return outNets.size();
                                                    }() } };

        json problems = json::array();

        for( const PNS::BRAID_BUNDLE::PROBLEM& p : bundle->Problems() )
        {
            problems.push_back( { { "kind", problemKind( p.m_kind ) },
                                  { "words", PNS::BRAID_BUNDLE::ProblemName( p.m_kind ) },
                                  { "s_mm", { toMm( p.m_s0 ), toMm( p.m_s1 ) } },
                                  { "from", pointJson( bundle->PointAt( p.m_s0 ) ) },
                                  { "to", pointJson( bundle->PointAt( p.m_s1 ) ) },
                                  { "at", pointJson( bundle->PointAt( ( p.m_s0 + p.m_s1 ) / 2 ) ) } } );
        }

        for( const wxString& p : layers.m_problems )
            problems.push_back( { { "kind", "PAD_LAYER" }, { "words", utf8( p ) } } );

        out["problems"] = problems;

        json collisions = json::array();

        for( const PNS::BRAID_PLACER::COLLISION& c : placer->CollisionList() )
        {
            json entry = { { "where", c.m_body ? "body" : c.m_fan ? "fan" : "body hit by a fan" },
                           { "net", netName( c.m_net ) },
                           { "piece", kindName( c.m_kind ) } };

            if( c.m_kind == PNS::ITEM::VIA_T )
            {
                entry["at"] = pointJson( c.m_seg.A );
            }
            else
            {
                entry["layer"] = utf8( placer->LayerName( c.m_layer ) );
                entry["from"] = pointJson( c.m_seg.A );
                entry["to"] = pointJson( c.m_seg.B );
            }

            entry["hits"] = { { "what", itemWords( c.m_obstacleParent ) },
                              { "kind", obstacleKind( c.m_obstacleKind, c.m_obstacleParent ) },
                              { "net", netName( c.m_obstacleNet ) },
                              { "layers", utf8( placer->LayerName( c.m_obstacleLayers.Start() ) )
                                                  + ( c.m_obstacleLayers.Start()
                                                                      == c.m_obstacleLayers.End()
                                                              ? std::string()
                                                              : ".." + utf8( placer->LayerName(
                                                                        c.m_obstacleLayers.End() ) ) ) } };
            collisions.push_back( entry );
        }

        out["collisions"] = { { "total", placer->Collisions() },
                              { "body", placer->BodyCollisions() },
                              { "fans", placer->FanCollisions() },
                              { "list", collisions } };

        json leftOut = json::array();

        for( const PNS::BRAID_BUNDLE::FAN_GAP& gap : bundle->FanGaps() )
        {
            leftOut.push_back( { { "net", name( gap.m_net ) },
                                 { "end", gap.m_peel ? "exit" : gap.m_atEnd ? "end" : "start" },
                                 { "lane", pointJson( gap.m_lane ) },
                                 { "pad", pointJson( gap.m_pad ) } } );
        }

        out["left_out"] = leftOut;

        json fans = json::array();

        for( const PNS::BRAID_BUNDLE::RUN& run : bundle->Runs() )
        {
            fans.push_back( { { "net", name( run.m_net ) },
                              { "start_pad", pointJson( run.m_startPad ) },
                              { "end_pad", pointJson( run.m_endPad ) },
                              { "start", fanHow( run.m_startFan ) },
                              { "end", fanHow( run.m_endFan ) },
                              { "dives", bundle->Plan() && bundle->Plan()->Dives( run.m_net ) },
                              { "width_mm", run.m_net >= 0 && run.m_net < (int) nets.size()
                                                    ? toMm( placer->NetTrackWidth( nets[run.m_net] ) )
                                                    : toMm( placer->TrackWidth() ) } } );
        }

        out["runs"] = fans;

        // Peel-offs: how many nets connect, where each goes, who leaves where, the stretches
        out["connected"] = { { "nets", placer->ConnectedNets() },
                             { "of", (int) placer->Destinations().size()
                                             + (int) placer->NotReached().size() } };

        json dests = json::array();

        for( int i = 0; i < (int) placer->Destinations().size(); i++ )
        {
            const PNS::BRAID_PLACER::DESTINATION& d = placer->Destinations()[i];

            dests.push_back( { { "net", name( i ) },
                               { "pad", utf8( placer->PadWords( d.m_pad ) ) },
                               { "at", pointJson( d.m_pos ) },
                               { "first_beside_spine", d.m_beside },
                               { "sent_to_end", d.m_toEnd },
                               { "leaves_along_the_way", bundle->ExitOf( i ) != nullptr } } );
        }

        out["destinations"] = dests;

        json far = json::array();

        for( const PNS::BRAID_PLACER::NOT_REACHED& n : placer->NotReached() )
        {
            far.push_back( { { "net", netName( n.m_net ) },
                             { "pad", utf8( placer->PadWords( n.m_pad ) ) },
                             { "off_spine_mm", toMm( n.m_off ) } } );
        }

        out["not_reached"] = far;

        json exits = json::array();

        for( size_t k = 0; k < bundle->Exits().size(); k++ )
        {
            const PNS::BRAID_BUNDLE::EXIT& e = bundle->Exits()[k];

            exits.push_back( { { "number", (int) k + 1 },
                               { "net", name( e.m_net ) },
                               { "side", PNS::BRAID_EXITS::SideName( e.m_side ) },
                               { "s_mm", toMm( e.m_s ) },
                               { "wants_s_mm", toMm( e.m_pref ) },
                               { "at", pointJson( bundle->PointAt( e.m_s ) ) },
                               { "lane", pointJson( e.m_lane ) },
                               { "pad", pointJson( e.m_pad ) },
                               { "layer", utf8( placer->LayerName( e.m_layer ) ) },
                               { "drawn", e.m_drawn },
                               { "peel", e.m_drawn ? fanHow( e.m_how ) : std::string( "LEFT_OUT" ) } } );
        }

        out["exits"] = exits;

        json stretches = json::array();

        if( bundle->PeelsOff() && bundle->Plan() && bundle->Plan()->Scheduled() )
        {
            for( const PNS::BRAID_EXITS::STRETCH& st : bundle->Plan()->Stretches() )
            {
                json from = json::array();
                json to = json::array();

                for( int net : st.m_from )
                    from.push_back( name( net ) );

                for( int net : st.m_to )
                    to.push_back( name( net ) );

                stretches.push_back( { { "s_mm", { toMm( st.m_s0 ), toMm( st.m_s1 ) } },
                                       { "stage", st.m_stage >= 0 ? st.m_stage + 1 : 0 },
                                       { "nets", from },
                                       { "nets_after", to } } );
            }
        }

        out["stretches"] = stretches;

        json exitProblems = json::array();
        const auto words = placer->ExitProblemText();

        for( size_t k = 0; k < bundle->ExitProblems().size(); k++ )
        {
            const PNS::BRAID_EXITS::PROBLEM& p = bundle->ExitProblems()[k];
            json                             outside = json::array();

            for( int net : p.m_outside )
                outside.push_back( name( net ) );

            exitProblems.push_back( { { "kind", PNS::BRAID_EXITS::ProblemName( p.m_kind ) },
                                      { "net", p.m_net >= 0 ? name( p.m_net ) : std::string() },
                                      { "s_mm", toMm( p.m_s ) },
                                      { "at", pointJson( bundle->PointAt( p.m_s ) ) },
                                      { "by_mm", toMm( p.m_by ) },
                                      { "outside", outside },
                                      { "words", k < words.size() ? utf8( words[k].second )
                                                                  : std::string() } } );
        }

        out["exit_problems"] = exitProblems;

        std::map<std::string, double> length;
        int                           vias = 0;

        for( const PNS::BRAID_BUNDLE::RUN& run : bundle->Runs() )
        {
            for( const PNS::BRAID_BUNDLE::PIECE& piece : run.m_pieces )
            {
                if( piece.m_kind == PNS::BRAID_BUNDLE::PIECE_KIND::VIA )
                    vias++;
                else
                    length[utf8( placer->LayerName( piece.m_layer ) )] += piece.m_line.Length() / 1e6;
            }
        }

        out["track_mm_per_layer"] = length;
        out["via_count"] = vias;

        // How far the body was cut back from the spine's ends for the fans
        out["trim_mm"] = { toMm( bundle->TrimStart() ), toMm( bundle->TrimEnd() ) };

        out["width_mm"] = { { "plain", toMm( bundle->TightWidth() ) },
                            { "at_vias", toMm( bundle->Width() ) },
                            { "pitch_plain", toMm( bundle->TightPitch() ) },
                            { "pitch_at_vias", toMm( bundle->Pitch() ) },
                            { "lane_gap", toMm( bundle->LaneGap() ) },
                            { "lane_gap_raised", bundle->LaneGapRaised() },
                            { "uniform_pitch", bundle->UniformPitch() },
                            { "uniform_fallback", bundle->UniformFallback() },
                            { "spreads", (int) bundle->Spreads().size() } };

        // Where the lanes stand spread: per spread its ramp in, flat, ramp out (s_mm)
        json spreads = json::array();

        for( const PNS::BRAID_BUNDLE::SPREAD& z : bundle->Spreads() )
        {
            auto mm = []( double aS ) { return std::isfinite( aS ) ? json( toMm( aS ) ) : json(); };
            spreads.push_back( { mm( z.m_in ), mm( z.m_s0 ), mm( z.m_s1 ), mm( z.m_out ) } );
        }

        out["width_mm"]["spreads_mm"] = spreads;

        out["sizes"] = { { "track_width_mm", toMm( placer->TrackWidth() ) },
                         { "mixed_widths", placer->MixedWidths() },
                         { "clearance_mm", toMm( placer->Clearance() ) },
                         { "via_clearance_mm", toMm( placer->ViaClearance() ) },
                         { "track_width_min_mm", toMm( placer->MinTrackWidth() ) },
                         { "via_diameter_mm", toMm( placer->ViaDiameter() ) },
                         { "via_drill_mm", toMm( placer->ViaDrill() ) },
                         { "via_min_mm", { toMm( placer->MinViaDiameter() ),
                                           toMm( placer->MinViaDrill() ) } },
                         { "ramp_slope", placer->RampSlope() },
                         { "ramp_mm", bundle->RampLength() / 1e6 } };

        const PNS::BRAID_FAN_PARAMS& fan = placer->FanParams();
        const bool                   sharp = fan.m_style == PNS::BRAID_FAN_PARAMS::STYLE::STAIRCASE;

        out["shape"] = { { "min_bend_radius_mm", toMm( placer->MinBendRadiusAsked() ) },
                         { "own_bend_radius_mm", toMm( placer->OwnBendRadius() ) },
                         { "corner_radius_mm", bundle->CornerRadius() / 1e6 },
                         { "corner_arcs", [&]()
                                          {
                                              json arcs = json::array();

                                              for( const auto& [r, turn] : bundle->CornerArcs() )
                                                  arcs.push_back( { { "radius_mm", toMm( r ) },
                                                                    { "turn_deg", turn * 180.0 / M_PI } } );

                                              return arcs;
                                          }() },
                         { "crossing_slope", placer->CrossingSlope() },
                         { "crossing_slope_used", bundle->CrossingSlopeUsed() },
                         { "crossing_lead_mm", toMm( placer->CrossingLead() ) },
                         { "fan", { { "style", sharp ? "45" : "curved" },
                                    { "min_radius_mm", toMm( placer->FanMinRadius() ) },
                                    { "stagger", fan.m_deltaStagger },
                                    { "handle", fan.m_handle },
                                    { "pad_run_mm", toMm( fan.m_padRun ) },
                                    { "via_fan", fan.m_viaFan },
                                    { "via_fan_rows", fan.m_viaFanRows },
                                    { "via_fan_margin_mm", toMm( fan.m_viaFanMargin ) },
                                    { "via_fan_shifts", fan.m_viaFanShifts },
                                    { "via_fan_candidates", fan.m_viaFanCandidates },
                                    { "escape_spots", fan.m_escapeSpots },
                                    { "via_in_pad", fan.m_viaInPad },
                                    { "facing_rows", fan.m_facingRows },
                                    { "arcs", fan.m_arcs } } },
                         { "row_alongside", { { "on", placer->RowAlongside() },
                                              { "pads", placer->RowPads() },
                                              { "angle_deg", placer->RowAngle() } } },
                         { "destination_reach_mm", toMm( placer->DestinationReach() ) } };

        json arrival = json::array();

        for( const PNS::BRAID_PLACER::ARRIVAL_HINT& hint : placer->ArrivalHints() )
        {
            arrival.push_back( { { "end", hint.m_atEnd ? "end" : "start" },
                                 { "vias", hint.m_vias },
                                 { "mirrored_vias", hint.m_mirroredVias } } );
        }

        json underpass = json::array();

        for( const PNS::BRAID_PLACER::UNDERPASS_HINT& hint : placer->UnderpassHints() )
        {
            underpass.push_back( { { "underpass", hint.m_underpass },
                                   { "at", pointJson( hint.m_at ) },
                                   { "vias", hint.m_vias },
                                   { "net", netName( hint.m_net ) },
                                   { "track_end", pointJson( hint.m_trackEnd ) },
                                   { "end_distance_mm", hint.m_endDistance / 1e6 },
                                   { "tracks", hint.m_tracks } } );
        }

        out["hints"] = { { "arrival", arrival }, { "underpass", underpass } };

        // The layer change: as asked, and where the bundle has it (clamped to the body)
        json layerChange = { { "asked_mm", nullptr }, { "s_mm", nullptr } };

        if( placer->LayerChangeAsked() )
            layerChange["asked_mm"] = toMm( KiROUND( *placer->LayerChangeAsked() ) );

        if( bundle->LayerChange() )
            layerChange["s_mm"] = toMm( KiROUND( *bundle->LayerChange() ) );

        out["layer_change"] = layerChange;

        out["plan"] = { { "text", utf8( placer->PlanText() ) },
                        { "hand_made_groups", placer->UsesHandMadeGroups() },
                        { "hand_made_dropped", placer->HandMadeGroupsDropped() } };

        json stages = json::array();

        for( int k = 0; k < (int) bundle->Windows().size(); k++ )
        {
            const PNS::BRAID_BUNDLE::WINDOW& w = bundle->Windows()[k];
            json                             stageNets = json::array();

            if( bundle->Plan() && w.m_stage < bundle->Plan()->StageCount() )
            {
                for( int n : bundle->Plan()->StageNets( w.m_stage ) )
                    stageNets.push_back( name( n ) );
            }

            stages.push_back( { { "stage", w.m_stage + 1 },
                                { "from", pointJson( bundle->PointAt( w.m_s0 ) ) },
                                { "to", pointJson( bundle->PointAt( w.m_s1 ) ) },
                                { "s_mm", { toMm( w.m_s0 ), toMm( w.m_s1 ) } },
                                { "nets", stageNets },
                                { "nudge_mm", toMm( bundle->StageNudge( w.m_stage ) ) } } );

            for( const PNS::BRAID_BUNDLE::NUDGE_NOTE& note : bundle->NudgeNotes() )
            {
                if( note.m_stage != w.m_stage )
                    continue;

                stages.back()["nudge_asked_mm"] = toMm( note.m_asked );
                stages.back()["nudge_squeezed"] = note.m_squeezed;

                if( note.m_stop != PNS::BRAID_BUNDLE::NUDGE_STOP::NONE )
                    stages.back()["nudge_stopped_by"] =
                            PNS::BRAID_BUNDLE::NudgeStopWords( note.m_stop );
            }
        }

        out["stages"] = stages;

        json spine = json::array();

        for( size_t i = 0; i < placer->Spine().size(); i++ )
            spine.push_back( { { "index", (int) i }, { "at", pointJson( placer->Spine()[i] ) } } );

        out["spine"] = spine;
        out["length_mm"] = toMm( bundle->Length() );

        json detours = json::array();

        for( const PNS::BRAID_BUNDLE::DEFLECTION& d : bundle->Deflections() )
        {
            detours.push_back( { { "from", pointJson( d.m_from ) },
                                 { "to", pointJson( d.m_to ) },
                                 { "around", pointJson( d.m_at ) },
                                 { "shift_mm", toMm( d.m_shift ) } } );
        }

        out["detours"] = detours;

        json underpasses = json::array();

        for( const PNS::BRAID_BUNDLE::SPAN& span : bundle->Underpasses() )
        {
            underpasses.push_back( { { "from", pointJson( bundle->PointAt( span.m_s0 ) ) },
                                     { "to", pointJson( bundle->PointAt( span.m_s1 ) ) } } );
        }

        out["underpasses"] = underpasses;

        auto otherFrom =
                [&]() -> const char*
                {
                    switch( layers.m_otherFrom )
                    {
                    case PNS::BRAID_PLACER::OTHER_FROM::CHOSEN:   return "chosen";
                    case PNS::BRAID_PLACER::OTHER_FROM::PAIR:     return "layer pair";
                    case PNS::BRAID_PLACER::OTHER_FROM::FALLBACK: return "fallback";
                    }

                    return "?";
                };

        out["layers"] = { { "front", utf8( placer->LayerName( layers.m_front ) ) },
                          { "other", utf8( placer->LayerName( layers.m_other ) ) },
                          { "other_from", otherFrom() },
                          { "via_type", viaTypeName( layers.m_viaType ) },
                          { "via_span", { utf8( placer->LayerName( layers.m_viaLayers.Start() ) ),
                                          utf8( placer->LayerName( layers.m_viaLayers.End() ) ) } },
                          { "blind_refused", layers.m_blindRefused },
                          { "through_only", layers.m_throughOnly },
                          { "text", utf8( placer->LayerPairText() ) } };

        out["ms"] = { { "rebuild", placer->LastBundleMs() },
                      { "collisions", placer->LastCollisionMs() } };

        // The regroup handles last: working them out builds every option (and puts back what
        // was on show)
        json handles = json::array();
        std::vector<PNS::BRAID_PLACER::REGROUP_HANDLE> found;

        if( placer->IsEditing() )
            found = placer->RegroupHandles();

        for( const PNS::BRAID_PLACER::REGROUP_HANDLE& h : found )
        {
            json options = json::array();

            if( placer->BeginRegroup( h.m_net ) )
            {
                const auto& list = placer->RegroupOptions();

                for( int i = 0; i < (int) list.size(); i++ )
                {
                    const auto& o = list[i];

                    options.push_back( { { "option", i },
                                         { "kind", PNS::BRAID_PLAN::RegroupName( o.m_regroup.m_kind ) },
                                         { "words", utf8( placer->RegroupWords( i ) ) },
                                         { "target_stage", o.m_stage >= 0 ? json( o.m_stage + 1 )
                                                                          : json() },
                                         { "vias", o.m_vias },
                                         { "plan_vias", o.m_regroup.m_viaCount },
                                         { "stages", o.m_stages },
                                         { "open", o.m_available },
                                         { "why", utf8( o.m_why ) } } );
                }

                placer->EndRegroup( false );
            }

            handles.push_back( { { "net", netName( h.m_net ) },
                                 { "at", pointJson( h.m_pos ) },
                                 { "options", options } } );
        }

        out["regroup_handles"] = handles;
        out["picture"] = aName + ".svg";

        std::ofstream( m_outDir / ( aName + ".json" ) ) << out.dump( 2 ) << "\n";

        picture( aName, found );
    }

    /// The bundle on show over the board's copper, its vertices and stages numbered.
    void picture( const std::string& aName,
                  const std::vector<PNS::BRAID_PLACER::REGROUP_HANDLE>& aHandles )
    {
        PNS::BRAID_PLACER*       placer = m_placer;
        const PNS::BRAID_BUNDLE* bundle = placer->Bundle();
        const auto&              layers = placer->BundleLayers();
        BRAID_QA::SVG            svg( m_name + ": " + aName );
        BOX2I                    area( bundle->RoundedSpine().front() );

        for( const VECTOR2I& p : placer->Spine() )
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

        // Copper accepted earlier in this run, in colour
        drawAccepted( svg, &area );

        // The spine as drawn
        svg.Polyline( placer->Spine(), pcbIUScale.mmToIU( 0.04 ), "#7f7f7f", 0.6 );

        BRAID_QA::DrawBundle( svg, *bundle, layers.m_front, layers.m_other, placer->TrackWidth(),
                              placer->ViaDiameter(), placer->ViaDrill(), 0,
                              m_iface.GetBoardLayerFromPNSLayer( layers.m_front ),
                              m_iface.GetBoardLayerFromPNSLayer( layers.m_other ),
                              utf8( placer->LayerPairText() ) );

        for( const PNS::BRAID_PLACER::COLLISION& c : placer->CollisionList() )
        {
            svg.Circle( ( c.m_seg.A + c.m_seg.B ) / 2, pcbIUScale.mmToIU( 0.5 ), "none", 1.0,
                        c.m_body ? "#ff00ff" : "#7f7f7f", pcbIUScale.mmToIU( 0.05 ) );
        }

        const int label = pcbIUScale.mmToIU( 1.1 );

        // Stages: "S1" beside each window, on the left of the spine's direction
        for( const PNS::BRAID_BUNDLE::WINDOW& w : bundle->Windows() )
        {
            const double s = ( w.m_s0 + w.m_s1 ) / 2.0;
            const double side = bundle->HalfWidthAt( s ) + pcbIUScale.mmToIU( 1.6 );

            svg.Polyline( { bundle->PointAt( w.m_s0, side - label ),
                            bundle->PointAt( w.m_s1, side - label ) },
                          pcbIUScale.mmToIU( 0.12 ), "#6a3d9a", 0.9 );
            svg.Text( bundle->PointAt( s, side ), "S" + std::to_string( w.m_stage + 1 ), label,
                      "#6a3d9a" );
        }

        // Regroup handles: a ring on each dive via, the net named
        for( const PNS::BRAID_PLACER::REGROUP_HANDLE& h : aHandles )
        {
            svg.Circle( h.m_pos, placer->ViaDiameter() * 2, "none", 1.0, "#17becf",
                        pcbIUScale.mmToIU( 0.08 ) );
            svg.Text( h.m_pos + VECTOR2I( 0, -placer->ViaDiameter() * 3 / 2 ), netName( h.m_net ),
                      label * 2 / 3, "#0e7c86", false );
        }

        // Spine vertices, numbered as "move" and "remove" take them
        for( size_t i = 0; i < placer->Spine().size(); i++ )
        {
            const VECTOR2I& p = placer->Spine()[i];

            svg.Circle( p, pcbIUScale.mmToIU( 0.5 ), "#000000", 0.85 );
            svg.Text( p + VECTOR2I( 0, -pcbIUScale.mmToIU( 1.0 ) ), std::to_string( i ), label );
        }

        const wxString refusal = placer->CommitRefusal();

        svg.Caption( "black dots: spine vertices, numbered from 0; S1..: stages (purple); teal "
                     "rings: regroup handles, net named" );
        svg.Caption( "circled: collisions (magenta body, grey fans); grey line: the spine as "
                     "drawn" );
        svg.Caption( refusal.IsEmpty() ? std::string( "accept: would be taken" )
                                       : "accept: " + utf8( refusal ) );

        for( const auto& [label2, text] : placer->Status( true ) )
        {
            if( label2 != wxT( "Editing" ) )
                svg.Caption( utf8( label2 ) + ": " + utf8( text ) );
        }

        writePicture( svg, aName );
    }

    /// Accepted copper in its layer colours, within aArea (null: everywhere).
    void drawAccepted( BRAID_QA::SVG& aSvg, const BOX2I* aArea )
    {
        for( int pass = 0; pass < 2; pass++ )
        {
            for( PCB_TRACK* track : m_board->Tracks() )
            {
                if( !m_accepted.count( track ) )
                    continue;

                if( aArea && !track->GetBoundingBox().Intersects( *aArea ) )
                    continue;

                if( pass == 0 && track->Type() != PCB_VIA_T )
                {
                    aSvg.Polyline( { track->GetStart(), track->GetEnd() }, track->GetWidth(),
                                   BRAID_QA::LayerColor( track->GetLayer() ), 0.85, "", false );
                }
                else if( pass == 1 && track->Type() == PCB_VIA_T )
                {
                    PCB_VIA* via = static_cast<PCB_VIA*>( track );
                    aSvg.Circle( via->GetPosition(), via->GetWidth( via->TopLayer() ), "#b8860b",
                                 0.9, "none", 0, false );
                    aSvg.Circle( via->GetPosition(), via->GetDrillValue(), "#ffffff", 1.0, "none",
                                 0, false );
                }
            }
        }
    }

    /// board.svg: the whole board, every accepted bundle in colour and named.
    void boardPicture()
    {
        if( !m_board )
            return;

        BOX2I area = m_board->GetBoardEdgesBoundingBox();

        if( area.GetWidth() <= 0 )
            area = m_board->ComputeBoundingBox( false );

        BRAID_QA::SVG svg( "board: " + m_boardPath.filename().string() );

        svg.Include( area.GetOrigin() );
        svg.Include( area.GetEnd() );
        BRAID_QA::DrawBoardCopper( svg, m_board.get(), area );
        drawAccepted( svg, nullptr );

        SHAPE_LINE_CHAIN edge;
        edge.Append( area.GetOrigin() );
        edge.Append( VECTOR2I( area.GetRight(), area.GetTop() ) );
        edge.Append( area.GetEnd() );
        edge.Append( VECTOR2I( area.GetLeft(), area.GetBottom() ) );
        edge.SetClosed( true );
        edge.Append( area.GetOrigin() );
        svg.Chain( edge, pcbIUScale.mmToIU( 0.15 ), "#000000", 0.6 );

        // Footprint references, small, so pads named in a job can be found
        for( FOOTPRINT* fp : m_board->Footprints() )
        {
            svg.Text( fp->GetPosition() + VECTOR2I( 0, -pcbIUScale.mmToIU( 2.2 ) ),
                      utf8( fp->GetReference() ), pcbIUScale.mmToIU( 1.2 ), "#2ca02c", false );
        }

        for( const BUNDLE_RECORD& r : m_records )
        {
            if( r.hasLabel && r.accepted )
                svg.Text( r.label, r.name, pcbIUScale.mmToIU( 2.0 ) );
        }

        int accepted = 0;

        for( const BUNDLE_RECORD& r : m_records )
        {
            accepted += r.accepted ? 1 : 0;
            svg.Caption( r.name + ": " + ( r.accepted ? "accepted, " + std::to_string( r.tracks )
                                                                + " tracks, "
                                                                + std::to_string( r.vias ) + " vias"
                                                      : r.failed ? "not accepted: " + r.why
                                                                 : std::string( "not accepted" ) ) );
        }

        svg.Caption( std::to_string( accepted ) + " bundles accepted; accepted copper in layer "
                     "colours (F.Cu red, B.Cu blue, In1.Cu olive, In2.Cu orange), the board's own "
                     "grey" );
        writePicture( svg, "board" );
    }

    void writePicture( const BRAID_QA::SVG& aSvg, const std::string& aName )
    {
        const std::filesystem::path svgPath = m_outDir / ( aName + ".svg" );
        const std::filesystem::path pngPath = m_outDir / ( aName + ".png" );

        if( !aSvg.WriteTo( svgPath.string() ) )
            return;

        static const bool rsvg = std::system( "command -v rsvg-convert > /dev/null 2>&1" ) == 0;

        if( rsvg )
        {
            std::string cmd = "rsvg-convert -b white -o '" + pngPath.string() + "' '"
                              + svgPath.string() + "'";
            std::system( cmd.c_str() );
        }
    }

    void saveBoard( const std::filesystem::path& aPath )
    {
        std::filesystem::create_directories( aPath.parent_path() );

        PCB_IO_KICAD_SEXPR io;
        io.SaveBoard( wxString::FromUTF8( aPath.string() ), *m_board );
        m_outBoard = aPath;

        // The project (net classes, rules) and custom rules beside it, named to match
        for( const char* ext : { ".kicad_pro", ".kicad_dru" } )
        {
            std::filesystem::path from = m_boardPath;
            std::filesystem::path to = aPath;

            from.replace_extension( ext );
            to.replace_extension( ext );

            if( std::filesystem::exists( from ) )
                std::filesystem::copy_file( from, to,
                                            std::filesystem::copy_options::overwrite_existing );
        }
    }

    void writeStatus()
    {
        json bundles = json::array();

        for( const BUNDLE_RECORD& r : m_records )
        {
            bundles.push_back( { { "name", r.name },
                                 { "accepted", r.accepted },
                                 { "failed", r.failed },
                                 { "why", r.why },
                                 { "tracks", r.tracks },
                                 { "vias", r.vias },
                                 { "steps", r.steps } } );
        }

        json status = { { "board", m_boardPath.string() },
                        { "out_board", m_outBoard.empty() ? json() : json( m_outBoard.string() ) },
                        { "error", m_error },
                        { "bundles", bundles },
                        { "braids", m_board ? braidsJson() : json::array() },
                        { "board_picture", "board.svg" } };

        if( !m_outDir.empty() )
            std::ofstream( m_outDir / "status.json" ) << status.dump( 2 ) << "\n";
    }

    SETTINGS_MANAGER          m_settingsManager;
    std::unique_ptr<BOARD>    m_board;
    PNS::ROUTER               m_router;
    DRIVE_IFACE               m_iface;
    PNS::ROUTING_SETTINGS     m_routingSettings;

    json                      m_job;
    std::filesystem::path     m_base;
    std::filesystem::path     m_outDir;
    std::filesystem::path     m_boardPath;
    std::filesystem::path     m_outBoard;
    std::string               m_error;

    std::string               m_name;
    PNS::BRAID_PLACER*        m_placer = nullptr;
    std::vector<PNS::ITEM*>   m_items;
    json                      m_pads;      ///< The bundle's "pads", to find them again
    PCB_LAYER_ID              m_front = F_Cu;
    std::optional<std::pair<PCB_LAYER_ID, PCB_LAYER_ID>> m_pair;

    std::vector<BUNDLE_RECORD> m_records;
    std::set<const PCB_TRACK*> m_accepted;
    std::vector<PCB_BRAID*>    m_braids;    ///< Accepted as braids, in order (the board's)
    PCB_BRAID*                 m_reopen = nullptr;   ///< The braid edited again, if any
};

/// A job of qa/data/pcbnew/braid_trial (boards cut down from the trial on real boards), run
/// into a temporary folder; aDrive holds the records.
std::filesystem::path runTrial( BRAID_DRIVE& aDrive, const std::string& aJob )
{
    const std::filesystem::path job =
            std::filesystem::path( KI_TEST::GetPcbnewTestDataDir() ) / "braid_trial" / ( aJob + ".json" );
    const std::filesystem::path out =
            std::filesystem::temp_directory_path() / ( "braid_trial_" + aJob );

    std::filesystem::remove_all( out );
    BOOST_REQUIRE_MESSAGE( aDrive.Run( job, out ), aDrive.Error() );
    return out;
}


json loadJson( const std::filesystem::path& aFile )
{
    std::ifstream in( aFile );
    return json::parse( in );
}

} // namespace


BOOST_AUTO_TEST_SUITE( BraidDrive )


/**
 * Trial finding 4, on the boards it was found on: pads tied across the spine (PCI fingers with
 * A and B sides at one place, a two-row header) made crossings of their own.  Before: 9 vias
 * (one stage, three nets diving) on the fingers and 18 on the header; now none of the fingers'
 * vias is a stage's, and the header's stages are only its real crossings (3 nets dive).
 */
/**
 * Trial finding 18: a layer pair named by one bundle stayed in the router's sizes for the next,
 * which named none.  The second bundle's other layer is now what it is alone (the fallback),
 * not In2.Cu.
 */
BOOST_AUTO_TEST_CASE( TrialLayerPairLeak )
{
    BRAID_DRIVE                 drive;
    const std::filesystem::path out = runTrial( drive, "cf_leak" );
    const json                  first = loadJson( out / "first.json" );
    const json                  second = loadJson( out / "second.json" );
    const json                  alone = loadJson( out / "alone.json" );

    BOOST_CHECK_EQUAL( first["layers"]["other"].get<std::string>(), "In2.Cu" );
    BOOST_CHECK_EQUAL( second["layers"]["other"].get<std::string>(),
                       alone["layers"]["other"].get<std::string>() );
    BOOST_CHECK_EQUAL( second["layers"]["other_from"].get<std::string>(), "fallback" );
}


/**
 * Trial finding 20: the board steps (unfill zones, delete a via, a track or a net's copper in a
 * box, DRC) and naming one of two pads with the same number ("SW201.1#2", "SW201.2@B.Cu").
 */
BOOST_AUTO_TEST_CASE( TrialBoardSteps )
{
    BRAID_DRIVE                 drive;
    const std::filesystem::path out = runTrial( drive, "cf_steps" );

    BOOST_REQUIRE_EQUAL( drive.Records().size(), 3 );

    const BUNDLE_RECORD& board = drive.Records()[0];

    BOOST_REQUIRE_EQUAL( board.steps.size(), 5 );
    BOOST_CHECK( board.steps[0]["ok"].get<bool>() );
    BOOST_CHECK( board.steps[1]["ok"].get<bool>() );
    BOOST_CHECK( board.steps[1].contains( "errors" ) );
    BOOST_TEST_MESSAGE( "drc: " << board.steps[1]["errors"].dump() << " errors in "
                        << board.steps[1]["ms"].dump() << " ms" );
    BOOST_CHECK_EQUAL( board.steps[2]["deleted"].size(), 1 );

    // The GND vias standing in the box (three), and its tracks lying in it
    int vias = 0;

    for( const json& gone : board.steps[3]["deleted"] )
    {
        BOOST_CHECK_EQUAL( gone["net"].get<std::string>(), "GND" );
        vias += gone["kind"].get<std::string>() == "via" ? 1 : 0;
    }

    BOOST_CHECK_EQUAL( vias, 3 );

    // Nothing at the last point: the step fails, with its reason
    BOOST_CHECK( !board.steps[4]["ok"].get<bool>() );
    BOOST_CHECK_MESSAGE( board.why.find( "nothing to delete" ) != std::string::npos, board.why );

    // Twin pads found (the bundle then fails on its snapshot, there being no bundle yet); a
    // third pad 1 there is not
    BOOST_CHECK_MESSAGE( drive.Records()[1].why.find( "no pad" ) == std::string::npos,
                         drive.Records()[1].why );
    BOOST_CHECK_MESSAGE( drive.Records()[2].why.find( "no pad SW201.1#3" ) != std::string::npos,
                         drive.Records()[2].why );
}


/**
 * Trial 2, finding 1: a board step (unfill_zones, delete) syncs the router's world again, which
 * freed the pads found at the bundle's start: the spine step after it crashed.  The pads are
 * found again when the spine is drawn.  Steps after an accept were passed over in silence: the
 * board's steps run now (drc, refilling the zones first when asked), the bundle's are recorded
 * as skipped.
 */
BOOST_AUTO_TEST_CASE( TrialBoardStepsAfter )
{
    BRAID_DRIVE drive;
    runTrial( drive, "board_steps_after" );

    BOOST_REQUIRE_EQUAL( drive.Records().size(), 1 );

    const BUNDLE_RECORD& a = drive.Records()[0];

    BOOST_CHECK_MESSAGE( a.accepted, a.why );
    BOOST_REQUIRE_EQUAL( a.steps.size(), 6 );

    for( const json& step : a.steps )
        BOOST_CHECK_MESSAGE( step["ok"].get<bool>(), step.dump() );

    BOOST_CHECK( a.steps[3].contains( "refilled_zones" ) );
    BOOST_CHECK( a.steps[3].contains( "errors" ) );
    BOOST_CHECK( a.steps[4].contains( "skipped" ) );
    BOOST_CHECK( !a.steps[5].contains( "skipped" ) );
    BOOST_CHECK( a.steps[5].contains( "zones" ) );
}


/**
 * Trial 2, finding 2: "Left out: 6 nets stop where their copper ends" in a 4 net bundle: it
 * counted the ends left out, a net left out at both counting twice.  It counts nets now, the
 * ends beside them when there are more.  cf_leak's second bundle leaves 3 nets out at 6 ends.
 */
BOOST_AUTO_TEST_CASE( TrialLeftOutCountsNets )
{
    BRAID_DRIVE                 drive;
    const std::filesystem::path out = runTrial( drive, "cf_leak" );

    for( const char* name : { "first", "second", "alone" } )
    {
        const json snap = loadJson( out / ( std::string( name ) + ".json" ) );
        std::set<std::string> nets;
        std::string           line;

        for( const json& gap : snap["left_out"] )
            nets.insert( gap["net"].get<std::string>() );

        for( const json& status : snap["status"] )
        {
            if( status["label"].get<std::string>() == "Left out" )
                line = status["text"].get<std::string>();
        }

        BOOST_TEST_MESSAGE( name << ": " << line );
        BOOST_CHECK_EQUAL( snap["counts"]["left_out_nets"].get<int>(), (int) nets.size() );

        if( nets.empty() )
        {
            BOOST_CHECK( line.empty() );
            continue;
        }

        BOOST_CHECK_LE( nets.size(), snap["nets"].size() );
        BOOST_CHECK_EQUAL( std::atoi( line.c_str() ), (int) nets.size() );

        if( nets.size() < snap["left_out"].size() )
        {
            BOOST_CHECK_MESSAGE( line.find( "at " + std::to_string( snap["left_out"].size() )
                                            + " ends" ) != std::string::npos,
                                 line );
        }
    }
}


/**
 * Trial 2, finding 3: coldfire's BDM job, unchanged (cut-down board).  Its end pads lie in a row
 * beside the spine's end: all four peeled off at one spot ("crowded"), and the row, as pads tied
 * across, took the start's order, so the end fan could not reach them: 0 of 4 connected.  The
 * crowded exits now ride to the end and the end fan takes them; a row of more than two pads keeps
 * its order along the spine (the plan of the first trial: PST0 and PST1 dive); the fans' room
 * cut back at an end is dropped when the bundle without it connects more.
 */
BOOST_AUTO_TEST_CASE( TrialRowAtTheEnd )
{
    BRAID_DRIVE                 drive;
    const std::filesystem::path out = runTrial( drive, "cf_bdm" );
    const json                  snap = loadJson( out / "final.json" );
    std::map<double, int>       sideExitsAt;

    BOOST_TEST_MESSAGE( "bdm: " << snap["connected"].dump() << ", plan "
                        << snap["plan"]["text"].get<std::string>() );
    BOOST_CHECK_GE( snap["connected"]["nets"].get<int>(), 1 );
    BOOST_CHECK_EQUAL( snap["counts"]["stages"].get<int>(), 1 );
    BOOST_CHECK_EQUAL( snap["collisions"]["total"].get<int>(), 0 );

    for( const json& e : snap["exits"] )
        BOOST_CHECK_LE( ++sideExitsAt[e["s_mm"].get<double>()], 1 );
}


/**
 * Trial 2, finding 4: facing rows (D1 on the interf board, W1 on the video board) never went pad
 * to pad, and no status line said why.  The test for facing holds there (same order, the pads'
 * ways toward each other); other copper between the rows blocks the curves (a via of /PC-A9, a
 * track of 14MHZOUT).  The "Facing rows" line now says what blocks them.  pads_wall is
 * pads_board with a V1 track between J5 and J6.
 */
BOOST_AUTO_TEST_CASE( TrialFacingRowsSay )
{
    auto line =
            []( const json& aSnap, const std::string& aLabel )
            {
                for( const json& status : aSnap["status"] )
                {
                    if( status["label"].get<std::string>() == aLabel )
                        return status["text"].get<std::string>();
                }

                return std::string();
            };

    BRAID_DRIVE free;
    const json  open = loadJson( runTrial( free, "facing_free" ) / "free.json" );

    BOOST_CHECK( line( open, "Fanout" ).find( "facing rows: no body" ) != std::string::npos );
    BOOST_CHECK( line( open, "Facing rows" ).empty() );

    BRAID_DRIVE       walled;
    const json        wall = loadJson( runTrial( walled, "facing_wall" ) / "wall.json" );
    const std::string why = line( wall, "Facing rows" );

    BOOST_TEST_MESSAGE( "facing rows: " << why );
    BOOST_CHECK( line( wall, "Fanout" ).find( "facing rows: no body" ) == std::string::npos );
    BOOST_CHECK_MESSAGE( why.find( "blocked" ) != std::string::npos
                                 && why.find( "a track of V1" ) != std::string::npos,
                         why );
}


/**
 * Trial finding 22: the router holds keepouts and board edges as solids, as it holds pads, so
 * collisions with them were labelled "pad".  They are named for what they are now.
 */
BOOST_AUTO_TEST_CASE( CollisionKinds )
{
    BOARD board;
    ZONE  keepout( &board );
    ZONE  zone( &board );
    PCB_SHAPE edge( &board );
    PCB_SHAPE silk( &board );

    keepout.SetIsRuleArea( true );
    keepout.SetZoneName( wxT( "K1" ) );
    edge.SetLayer( Edge_Cuts );
    silk.SetLayer( F_SilkS );

    BOOST_CHECK_EQUAL( obstacleKind( PNS::ITEM::SOLID_T, &keepout ), "keepout" );
    BOOST_CHECK_EQUAL( obstacleKind( PNS::ITEM::SOLID_T, &zone ), "zone" );
    BOOST_CHECK_EQUAL( obstacleKind( PNS::ITEM::SOLID_T, &edge ), "board edge" );
    BOOST_CHECK_EQUAL( obstacleKind( PNS::ITEM::SOLID_T, &silk ), "drawing" );
    BOOST_CHECK_EQUAL( obstacleKind( PNS::ITEM::SOLID_T, nullptr ), "pad" );
    BOOST_CHECK_EQUAL( itemWords( &keepout ), "keepout K1" );
    BOOST_CHECK_EQUAL( itemWords( &edge ), "board edge" );
}


/// Trial finding 21: caption lines longer than the picture is wide wrap, none cut off.
BOOST_AUTO_TEST_CASE( CaptionsWrap )
{
    BRAID_QA::SVG svg( "narrow" );

    svg.Include( VECTOR2I( 0, 0 ) );
    svg.Include( VECTOR2I( pcbIUScale.mmToIU( 10 ), pcbIUScale.mmToIU( 10 ) ) );

    const std::string longLine = "Fits: DOES NOT FIT because the stages need more spine than "
                                 "there is and the body runs past the end of the spine; lengthen it";
    svg.Caption( longLine );

    const std::filesystem::path file = std::filesystem::temp_directory_path() / "braid_wrap.svg";
    BOOST_REQUIRE( svg.WriteTo( file.string() ) );

    std::ifstream in( file );
    std::string   text( ( std::istreambuf_iterator<char>( in ) ), std::istreambuf_iterator<char>() );
    std::string   seen;
    double        width = 0.0;

    std::sscanf( text.c_str() + text.find( "viewBox=\"" ) + 9, "%*f %*f %lf", &width );

    for( size_t at = text.find( "font-size=\"" ); at != std::string::npos;
         at = text.find( "font-size=\"", at + 1 ) )
    {
        const double font = std::atof( text.c_str() + at + 11 );
        const size_t open = text.find( '>', at ) + 1;
        const size_t close = text.find( "</text>", open );
        const std::string line = text.substr( open, close - open );

        if( line.find( "narrow" ) == 0 )
            continue;

        BOOST_CHECK_MESSAGE( line.size() * BRAID_QA::SVG::CAPTION_CHAR_WIDTH * font <= width,
                             "a caption line overruns the picture: " << line );
        seen += line.substr( line.find_first_not_of( ' ' ) ) + " ";
    }

    // Every word kept
    BOOST_CHECK_EQUAL( seen, longLine + " " );
}


/// Collisions of the bundle's copper with its own (another net's piece).
int selfCollisions( const json& aSnap )
{
    int count = 0;

    for( const json& c : aSnap["collisions"]["list"] )
        count += c["hits"]["what"].get<std::string>() == "bundle piece" ? 1 : 0;

    return count;
}


/**
 * Trial finding 5: a custom rule (cm5_dru.kicad_dru: 0.3 mm between tracks of the 100 ohm
 * class) was not used for the lane gap, which came from the net class (0.2 mm), so the lanes
 * collided with each other: 260 body pieces.  The gap now comes from the rule resolver for the
 * bundle's nets.  Finding 19: the second bundle asks for F.Cu where the start pads are on
 * B.Cu, and the step says so.
 */
BOOST_AUTO_TEST_CASE( TrialCustomClearance )
{
    BRAID_DRIVE                 drive;
    const std::filesystem::path out = runTrial( drive, "cm5_dru" );
    const json                  snap = loadJson( out / "r1.json" );

    BOOST_TEST_MESSAGE( "custom clearance: lane gap " << snap["width_mm"]["lane_gap"].dump()
                        << ", " << snap["collisions"]["total"].dump() << " collisions, "
                        << selfCollisions( snap ) << " between bundle nets" );
    BOOST_CHECK_CLOSE( snap["sizes"]["clearance_mm"].get<double>(), 0.3, 1e-6 );
    BOOST_CHECK_GE( snap["width_mm"]["lane_gap"].get<double>(), 0.3 - 1e-9 );
    BOOST_CHECK_EQUAL( selfCollisions( snap ), 0 );

    BOOST_REQUIRE_EQUAL( drive.Records().size(), 2 );
    const json& first = drive.Records()[1].steps[0];
    BOOST_CHECK_EQUAL( first["layer"].get<std::string>(), "B.Cu" );
    BOOST_CHECK( first.contains( "note" ) );
}


/**
 * Trial finding 3: nets of several classes in one bundle all took the first net's class width.
 * Each net now gets its own class's width (the 100 ohm pairs 0.18 mm by the custom rule, the
 * others their classes'), the lanes spaced for the widest, with no collision between them; a
 * width asked for applies to every net.  Peel-offs are off in the job: with them on, the
 * narrower class's nets end more than 12 mm from this spine and are not built (not reached).
 */
BOOST_AUTO_TEST_CASE( TrialMixedClasses )
{
    BRAID_DRIVE                 drive;
    const std::filesystem::path out = runTrial( drive, "cm5_mix" );
    const json                  snap = loadJson( out / "mix-1.json" );
    const json                  asked = loadJson( out / "mix-asked.json" );
    std::set<double>            widths;

    for( const json& run : snap["runs"] )
    {
        widths.insert( run["width_mm"].get<double>() );

        if( run["net"].get<std::string>().find( "DPHY0" ) != std::string::npos )
            BOOST_CHECK_CLOSE( run["width_mm"].get<double>(), 0.18, 1e-6 );
    }

    BOOST_TEST_MESSAGE( "mixed classes: " << widths.size() << " widths, spaced for "
                        << snap["sizes"]["track_width_mm"].dump() << "; "
                        << selfCollisions( snap ) << " collisions between bundle nets" );
    BOOST_CHECK_GT( widths.size(), 1 );
    BOOST_CHECK( snap["sizes"]["mixed_widths"].get<bool>() );
    BOOST_CHECK_CLOSE( snap["sizes"]["track_width_mm"].get<double>(), *widths.rbegin(), 1e-6 );
    BOOST_CHECK_EQUAL( selfCollisions( snap ), 0 );

    for( const json& run : asked["runs"] )
        BOOST_CHECK_CLOSE( run["width_mm"].get<double>(), 0.2, 1e-6 );

    BOOST_CHECK( !asked["sizes"]["mixed_widths"].get<bool>() );
}


/**
 * Trial finding 7: a stage nudged where its spreads did not settle made the whole bundle one
 * pitch throughout, 1.4 mm wide becoming 3.0 mm, with more collisions (30, from 18) and no
 * fewer problems.  The tight bundle is now kept, spread at its vias all the same (no lane
 * nearer another than the spacing), the spot that did not settle a problem of its own; one
 * pitch throughout is taken only with fewer problems, and the status says which is shown.
 *
 * Q2 and Q3 are with the via fan off, as the trial was: its room for the end pads (on F.Cu
 * only, the bundle on B.Cu) cuts the one pitch bundle's end back off a block, so with it on
 * (Q4) one pitch throughout has one problem fewer (4, against 5 with the spot that did not
 * settle) and is taken: 3.0 mm wide, 27 collisions against the tight bundle's 26.  Q4 checks
 * only that whichever is shown is clean between the bundle nets and says which it is.
 */
BOOST_AUTO_TEST_CASE( TrialNudgeKeepsTight )
{
    BRAID_DRIVE                 drive;
    const std::filesystem::path out = runTrial( drive, "cf_nudge" );
    const json                  plain = loadJson( out / "q2-1.json" );
    const json                  nudged = loadJson( out / "q3-1.json" );
    const json                  viaFan = loadJson( out / "q4-1.json" );
    int                         unsettled = 0;

    BOOST_TEST_MESSAGE( "nudged, via fan on: " << viaFan["width_mm"]["plain"].dump()
                        << " mm wide, one pitch " << viaFan["width_mm"]["uniform_pitch"].dump()
                        << ", " << viaFan["collisions"]["total"].dump() << " collisions" );
    BOOST_CHECK_EQUAL( selfCollisions( viaFan ), 0 );

    // Fallen back to one pitch, or spreads kept unsettled: the status says which.  (Hero
    // finding 4: with ramps over corners the spreads may settle, and there is nothing to say.)
    bool saidWhich = false;
    bool unsettledVia = false;

    for( const json& p : viaFan["problems"] )
        unsettledVia |= p["kind"].get<std::string>() == "UNSETTLED";

    for( const json& line : viaFan["status"] )
    {
        const std::string text = line["text"].get<std::string>();
        saidWhich |= text.find( viaFan["width_mm"]["uniform_pitch"].get<bool>() ? "fewer problems"
                                                                              : "did not spread" )
                     != std::string::npos;
    }

    if( viaFan["width_mm"]["uniform_fallback"].get<bool>() || unsettledVia )
        BOOST_CHECK( saidWhich );

    for( const json& p : nudged["problems"] )
        unsettled += p["kind"].get<std::string>() == "UNSETTLED" ? 1 : 0;

    BOOST_TEST_MESSAGE( "nudged: " << nudged["width_mm"]["plain"].dump() << " mm wide, "
                        << nudged["collisions"]["total"].dump() << " collisions (not nudged "
                        << plain["width_mm"]["plain"].dump() << " mm, "
                        << plain["collisions"]["total"].dump() << ")" );
    BOOST_CHECK( !nudged["width_mm"]["uniform_pitch"].get<bool>() );
    BOOST_CHECK_CLOSE( nudged["width_mm"]["plain"].get<double>(),
                       plain["width_mm"]["plain"].get<double>(), 1e-6 );
    BOOST_CHECK_LE( unsettled, 1 );
    BOOST_CHECK_EQUAL( selfCollisions( nudged ), 0 );
    BOOST_CHECK_LT( nudged["collisions"]["total"].get<int>(), 30 );

    bool said = false;

    for( const json& line : nudged["status"] )
        said |= line["text"].get<std::string>().find( "did not spread" ) != std::string::npos;

    BOOST_CHECK( said || unsettled == 0 );
}


/**
 * Trial finding 15: the fans' settings (style, least radius, stagger) gave the same start fan,
 * every net left out.  They do reach the fan (the snapshot's shape follows them, and a fan is
 * reused only when its key, which holds every shape number, is the same); the fan fails every
 * shape: a curved fan's last resort is each 45 degree shape, the hops and the walk.  The status
 * now says so, so that nobody turns the fan's knobs for nothing.
 */
BOOST_AUTO_TEST_CASE( TrialFailedFanSays )
{
    BRAID_DRIVE                 drive;
    const std::filesystem::path out = runTrial( drive, "cf_fans" );

    auto leftOutLine =
            []( const json& aSnap )
            {
                for( const json& line : aSnap["status"] )
                {
                    if( line["label"].get<std::string>() == "Left out" )
                        return line["text"].get<std::string>();
                }

                return std::string();
            };

    const json base = loadJson( out / "base.json" );
    const json sharp = loadJson( out / "s45.json" );
    const json radius = loadJson( out / "radius.json" );

    BOOST_CHECK_EQUAL( sharp["shape"]["fan"]["style"].get<std::string>(), "45" );
    BOOST_CHECK_CLOSE( radius["shape"]["fan"]["min_radius_mm"].get<double>(), 0.3, 1e-6 );
    BOOST_CHECK_EQUAL( base["left_out"].size(), sharp["left_out"].size() );
    BOOST_REQUIRE( !base["left_out"].empty() );
    BOOST_CHECK_MESSAGE( leftOutLine( base ).find( "every fan shape was tried" ) != std::string::npos,
                         leftOutLine( base ) );
    BOOST_CHECK_MESSAGE( leftOutLine( sharp ).find( "curved fans may yet" ) != std::string::npos,
                         leftOutLine( sharp ) );
}


/**
 * Trial finding 17: the layer pair F.Cu + In2.Cu on a board with through vias only silently
 * made blind vias.  By default the bundle now follows the board (no blind or buried via on it:
 * through vias, and the layers' status says why); allowed, blind; back to the board's way.
 */
BOOST_AUTO_TEST_CASE( TrialThroughViasOnly )
{
    BRAID_DRIVE                 drive;
    const std::filesystem::path out = runTrial( drive, "cf_through" );
    const json                  board = loadJson( out / "board.json" );
    const json                  allowed = loadJson( out / "allowed.json" );
    const json                  again = loadJson( out / "again.json" );

    BOOST_CHECK_EQUAL( board["layers"]["via_type"].get<std::string>(), "through" );
    BOOST_CHECK( board["layers"]["through_only"].get<bool>() );
    BOOST_CHECK_MESSAGE( board["layers"]["text"].get<std::string>().find( "no blind or buried" )
                                 != std::string::npos,
                         board["layers"]["text"].get<std::string>() );
    BOOST_CHECK_EQUAL( allowed["layers"]["via_type"].get<std::string>(), "blind" );
    BOOST_CHECK_EQUAL( again["layers"]["via_type"].get<std::string>(), "through" );
}


/**
 * Hero finding 2 (run r7): with the first two spine vertices moved a little, the body was cut
 * back 32 mm from the spine's start for the fan's room, and the start fan took the whole S-bend
 * as straight tracks.  The cut back for room is now bounded by what the fan lacks where every
 * pad first comes ahead (and a bundle width): the S-bend stays body.
 */
BOOST_AUTO_TEST_CASE( HeroFanRoomBounded )
{
    BRAID_DRIVE                 drive;
    const std::filesystem::path out = runTrial( drive, "hero_fanroom" );
    const json                  snap = loadJson( out / "f-1.json" );

    BOOST_TEST_MESSAGE( "cut back " << snap["trim_mm"].dump() << ", connected "
                        << snap["connected"].dump() );
    BOOST_CHECK_LT( snap["trim_mm"][0].get<double>(), 12.0 );
    BOOST_CHECK_GT( snap["connected"]["nets"].get<int>(), 0 );
}


/**
 * Hero finding 7: accept with nets left out committed their copper as dead-end stubs (11 on one
 * real job).  Accept now commits only the nets that connect and names the rest (they stay
 * ratsnest); the setting commit_left_out (off by default) commits them too, as before.
 */
BOOST_AUTO_TEST_CASE( HeroAcceptCommitsConnected )
{
    auto acceptOf =
            []( const BUNDLE_RECORD& aRecord )
            {
                for( const json& step : aRecord.steps )
                {
                    if( step["step"].contains( "accept" ) )
                        return step;
                }

                return json();
            };

    BRAID_DRIVE                 drive;
    const std::filesystem::path out = runTrial( drive, "hero_leftout" );
    const json                  snap = loadJson( out / "v-1.json" );

    BOOST_REQUIRE_EQUAL( drive.Records().size(), 1 );
    const json accept = acceptOf( drive.Records()[0] );

    BOOST_TEST_MESSAGE( "accept: committed " << accept["committed_nets"].dump() << ", left out "
                        << accept["left_out_nets"].dump() << ", " << accept["tracks"].dump()
                        << " tracks" );
    BOOST_REQUIRE( accept["ok"].get<bool>() );
    BOOST_CHECK( !accept["commit_left_out"].get<bool>() );
    BOOST_CHECK_EQUAL( (int) accept["committed_nets"].size(),
                       snap["connected"]["nets"].get<int>() );
    BOOST_CHECK_EQUAL( accept["committed_nets"].size() + accept["left_out_nets"].size(),
                       snap["nets"].size() );

    // ... and the status says what accept will commit
    bool said = accept["left_out_nets"].empty();

    for( const json& l : snap["status"] )
        said |= l["label"].get<std::string>() == "Commit";

    BOOST_CHECK( said );

    // The setting on: every net committed, stubs and all
    BRAID_DRIVE                 stubs;
    const std::filesystem::path out2 = runTrial( stubs, "hero_leftout_stubs" );
    const json                  all = acceptOf( stubs.Records()[0] );

    BOOST_TEST_MESSAGE( "commit_left_out: " << all["tracks"].dump() << " tracks" );
    BOOST_CHECK( all["commit_left_out"].get<bool>() );
    BOOST_CHECK( all["left_out_nets"].empty() );
    BOOST_CHECK_EQUAL( all["committed_nets"].size(), snap["nets"].size() );

    if( !accept["left_out_nets"].empty() )
        BOOST_CHECK_GT( all["tracks"].get<int>(), accept["tracks"].get<int>() );
}


/**
 * Hero finding 8 (run r2): facing rows lost a tie to the body ("it connects 5 nets, no more
 * than the body") though the body used vias for it.  A tie now goes pad to pad when the body
 * needs vias: no vias at all.
 */
BOOST_AUTO_TEST_CASE( HeroFacingRowsWinTies )
{
    BRAID_DRIVE                 drive;
    const std::filesystem::path out = runTrial( drive, "hero_tie" );
    const json                  snap = loadJson( out / "t-1.json" );

    BOOST_TEST_MESSAGE( "tie: " << snap["counts"].dump() << ", connected "
                        << snap["connected"].dump() );
    BOOST_CHECK_EQUAL( snap["counts"]["vias"].get<int>(), 0 );
    BOOST_CHECK_EQUAL( snap["connected"]["nets"].get<int>(), 5 );

    bool direct = false;

    for( const json& l : snap["status"] )
        direct |= l["text"].get<std::string>().find( "facing rows: no body" ) != std::string::npos;

    BOOST_CHECK( direct );
}


/**
 * Hero finding 3 (run r5): a hole a little too close to the spine got a 6.8 mm detour that ran
 * the bundle into the next hole and a part: an underpass more, 42 vias.  A detour is now checked
 * for the front layer blocked where the spine was not; such a detour is not taken (a combined
 * one around both is tried), and the spot is reported blocked instead.
 */
BOOST_AUTO_TEST_CASE( HeroDetourNoWorse )
{
    BRAID_DRIVE                 drive;
    const std::filesystem::path out = runTrial( drive, "hero_detour" );
    const json                  snap = loadJson( out / "d-1.json" );

    BOOST_TEST_MESSAGE( "detour: " << snap["counts"].dump() << ", detours "
                        << snap["detours"].dump() );
    BOOST_CHECK_LE( snap["counts"]["vias"].get<int>(), 30 );
    BOOST_CHECK_LE( snap["counts"]["underpasses"].get<int>(), 1 );

    for( const json& d : snap["detours"] )
        BOOST_CHECK_LT( std::abs( d["shift_mm"].get<double>() ), 3.0 );
}


/**
 * Hero finding 4 (runs r9 to r12, final braid A): on a curling spine the lanes held the via
 * pitch from the body's start to 41 mm ("the lanes did not spread at 1 via spot", the stages
 * squeezed): a spread opened and closed only on a straight long enough for its whole ramp, and
 * the S-bends have none.  With arcs a ramp now crosses corners, measured so that the inside lane
 * is no steeper than on a straight: the lanes stay tight to the stages.
 */
BOOST_AUTO_TEST_CASE( HeroCurlStaysTight )
{
    BRAID_DRIVE                 drive;
    const std::filesystem::path out = runTrial( drive, "hero_curl" );
    const json                  snap = loadJson( out / "c-1.json" );

    BOOST_TEST_MESSAGE( "curl: " << snap["width_mm"].dump() << ", problems "
                        << snap["problems"].size() << ", stages " << snap["stages"].dump() );

    for( const json& p : snap["problems"] )
    {
        BOOST_CHECK_NE( p["kind"].get<std::string>(), "UNSETTLED" );
        BOOST_CHECK_NE( p["kind"].get<std::string>(), "SQUEEZED" );
    }

    BOOST_CHECK( !snap["width_mm"]["uniform_pitch"].get<bool>() );
    BOOST_REQUIRE( !snap["width_mm"]["spreads_mm"].empty() );

    // Tight from the start into the curls (before: spread from the body's start), spread only
    // round the vias
    const json& first = snap["width_mm"]["spreads_mm"][0];
    BOOST_REQUIRE( !first[0].is_null() );
    BOOST_CHECK_GT( first[0].get<double>(), 5.0 );
    BOOST_CHECK_EQUAL( selfCollisions( snap ), 0 );
    BOOST_CHECK_EQUAL( snap["collisions"]["total"].get<int>(), 0 );
}


/**
 * Hero finding 8 (runs r14 to r16): a gentle bend of a narrow bundle was rounded at its own
 * radius, 1.8 mm: an arc of half a millimetre, a corner to the eye, until min_bend_radius was
 * raised.  A corner whose arc would be shorter than a bundle width now takes a larger radius
 * where the straights either side have the room.
 */
BOOST_AUTO_TEST_CASE( HeroGentleBendsCurve )
{
    BRAID_DRIVE                 drive;
    const std::filesystem::path out = runTrial( drive, "hero_gentle" );
    const json                  snap = loadJson( out / "g-1.json" );

    BOOST_TEST_MESSAGE( "gentle: " << snap["shape"]["corner_arcs"].dump() << ", own "
                        << snap["shape"]["corner_radius_mm"].dump() );
    BOOST_REQUIRE( !snap["shape"]["corner_arcs"].empty() );

    // Rounded well beyond the bundle's own radius, its arc near a bundle width long
    const double own = snap["shape"]["corner_radius_mm"].get<double>();
    const double width = snap["width_mm"]["plain"].get<double>();

    for( const json& arc : snap["shape"]["corner_arcs"] )
    {
        const double length = arc["radius_mm"].get<double>() * arc["turn_deg"].get<double>()
                              * M_PI / 180.0;
        BOOST_CHECK_GT( arc["radius_mm"].get<double>(), 1.5 * own );
        BOOST_CHECK_GT( length, 0.4 * width );
    }

    BOOST_CHECK_EQUAL( snap["collisions"]["total"].get<int>(), 0 );

    // ... but not where nets leave along the way: the hero bus's peels turn out of the lanes on
    // its gentle bends, and with them rounded wider four of them found no way to their pads
    BRAID_DRIVE                 bus;
    const std::filesystem::path out2 = runTrial( bus, "hero_peel" );
    const json                  peel = loadJson( out2 / "q-1.json" );

    BOOST_TEST_MESSAGE( "bus: " << peel["connected"].dump() );
    BOOST_CHECK_EQUAL( peel["connected"]["nets"].get<int>(), 10 );
}


/**
 * Hero finding 10: "fewer than two pads found" refused a single net, half the signal nets of a
 * real board.  One pad is now a braid of one: its spine, curved ends, layer change and accept.
 */
BOOST_AUTO_TEST_CASE( HeroBraidOfOne )
{
    BRAID_DRIVE                 drive;
    const std::filesystem::path out = runTrial( drive, "hero_one" );
    const json                  snap = loadJson( out / "o-1.json" );
    const json                  changed = loadJson( out / "o-2.json" );

    BOOST_REQUIRE_EQUAL( drive.Records().size(), 1 );
    BOOST_TEST_MESSAGE( "one: " << snap["connected"].dump() << ", " << snap["counts"].dump()
                        << "; layer change " << changed["counts"].dump() );
    BOOST_CHECK_EQUAL( snap["nets"].size(), 1 );
    BOOST_CHECK_EQUAL( snap["connected"]["nets"].get<int>(), 1 );
    BOOST_CHECK_EQUAL( snap["collisions"]["total"].get<int>(), 0 );
    BOOST_CHECK_EQUAL( changed["counts"]["vias"].get<int>(), 1 );
    BOOST_CHECK( drive.Records()[0].accepted );
}


/**
 * Hero finding 12 (dock runs/06, l4x): an exit asked at 4.5 mm landed at 28.9 mm, and the step
 * said ok and nothing more.  An exit landing far from the spot asked for now says where it
 * went and why (the nets outside it leave first, the inside of a turn, its stage, the runway).
 */
BOOST_AUTO_TEST_CASE( HeroExitSaysWhy )
{
    BRAID_DRIVE                 drive;
    const std::filesystem::path out = runTrial( drive, "hero_exit" );

    BOOST_REQUIRE_EQUAL( drive.Records().size(), 1 );
    const json& step = drive.Records()[0].steps[2];

    BOOST_TEST_MESSAGE( "exit: " << step.dump() );
    BOOST_REQUIRE( step["ok"].get<bool>() );

    if( step.contains( "s_mm" ) && std::abs( step["s_mm"].get<double>() - 1.0 ) > 0.5 )
    {
        BOOST_CHECK( step.contains( "warning" ) );
        BOOST_CHECK( !step.value( "exit_why", "" ).empty() );
    }
}


/**
 * Hero finding 1 (run r11): a stage nudge that could not move reported ok, nudged 0.0 mm, no
 * word why: the stages stood squeezed on what is blocked, and squeezed windows took no nudges.
 * Now they go as far as the straights allow, and a nudge landing short of the spot asked for
 * says what is in the way, in the step's result, the snapshot's stages and the status.
 */
BOOST_AUTO_TEST_CASE( HeroNudgeSays )
{
    BRAID_DRIVE                 drive;
    const std::filesystem::path out = runTrial( drive, "hero_nudge" );
    const json                  snap = loadJson( out / "n-1.json" );
    const json                  far = loadJson( out / "n-2.json" );

    BOOST_REQUIRE_EQUAL( drive.Records().size(), 1 );
    const BUNDLE_RECORD& rec = drive.Records()[0];

    // Stage 1 asked 6 mm with stage 2 not yet nudged: it stops at stage 2, and says so
    const json& first = rec.steps[1];
    BOOST_TEST_MESSAGE( "nudge 1: " << first.dump() );
    BOOST_CHECK( first["ok"].get<bool>() );
    BOOST_CHECK( first.contains( "warning" ) );
    BOOST_CHECK( !first.value( "stopped_by", "" ).empty() );

    // Both nudged: stage 2 moved; stage 1 as asked, or, where that spot is not legal, as near
    // as it is, saying what stopped it (since the spreads open and close on the curves too the
    // stages start 0.8 mm later here, and 6 mm on reaches the bend before the VBUS underpass)
    BOOST_REQUIRE_EQUAL( snap["stages"].size(), 2 );
    BOOST_TEST_MESSAGE( "stages: " << snap["stages"].dump() );

    if( std::abs( snap["stages"][0]["nudge_mm"].get<double>() - 6.0 ) > 0.12 )
        BOOST_CHECK( !snap["stages"][0].value( "nudge_stopped_by", "" ).empty() );

    BOOST_CHECK_GT( snap["stages"][1]["nudge_mm"].get<double>(), 5.0 );

    bool line = false;

    for( const json& l : snap["status"] )
        line |= l["label"].get<std::string>() == "Nudges";

    BOOST_CHECK( line );

    // Far past the end: it goes as far as it can, and says the body's end stopped it
    const json& past = rec.steps[4];
    BOOST_TEST_MESSAGE( "nudge to 200: " << past.dump() );
    BOOST_CHECK( past.contains( "warning" ) );
    BOOST_CHECK_GT( far["stages"][1]["nudge_mm"].get<double>(),
                    snap["stages"][1]["nudge_mm"].get<double>() );
    BOOST_CHECK( far["stages"][1].contains( "nudge_stopped_by" ) );
}


/**
 * Trial finding 16: rebuilds of a blocked bundle were slow.  Profiled on the interf board (8
 * nets blocked between DIP and PGA pins, three vertex moves): a third of each rebuild was the
 * one pitch alternative built in full, fans and all, to be judged on its problems and dropped.
 * It is now built without runs or fans (PARAMS::m_problemsOnly), in full only when taken: the
 * moves went from 88, 55 and 111 ms to 63, 29 and 79.  Here: with the stage nudged (the spreads
 * do not settle, so the alternative is built), no uniform build makes fans.
 */
BOOST_AUTO_TEST_CASE( TrialUniformAlternativeIsCheap )
{
    PNS::BRAID_BUNDLE::SetProfiling( true );
    PNS::BRAID_BUNDLE::ResetProfile();

    BRAID_DRIVE drive;
    runTrial( drive, "cf_nudge" );

    const std::string profile = PNS::BRAID_BUNDLE::ProfileText();

    PNS::BRAID_BUNDLE::SetProfiling( false );

    auto calls =
            [&]( const std::string& aPhase )
            {
                std::istringstream in( profile );
                std::string        line;

                while( std::getline( in, line ) )
                {
                    if( line.rfind( aPhase + " ", 0 ) == 0 )
                    {
                        std::istringstream fields( line.substr( aPhase.size() ) );
                        double             ms = 0.0;
                        long               count = 0;

                        fields >> ms >> count;
                        return count;
                    }
                }

                return 0L;
            };

    const long uniform = calls( "  uniform build" );
    const long buildAt = calls( "  buildAt" );
    const long fans = calls( "  fans" );

    BOOST_TEST_MESSAGE( "builds " << buildAt << ", of them one pitch alternatives " << uniform
                        << ", fans built " << fans );
    BOOST_CHECK_GT( uniform, 0 );
    // Each full build makes its fans at most twice (again for nets that surface after all); a
    // one pitch alternative judged on its problems makes none (hero finding 4: more of this
    // job's builds now settle and resurface, so the count is per full build)
    BOOST_CHECK_LE( fans, 2 * ( buildAt - uniform ) );
}


BOOST_AUTO_TEST_CASE( TrialTies )
{
    {
        BRAID_DRIVE                 drive;
        const std::filesystem::path out = runTrial( drive, "video_tie" );
        const json                  snap = loadJson( out / "p1-1.json" );

        BOOST_TEST_MESSAGE( "fingers: " << snap["counts"].dump() );
        BOOST_CHECK_EQUAL( snap["counts"]["stages"].get<int>(), 0 );
        BOOST_CHECK_LE( snap["counts"]["vias"].get<int>(), 3 );
    }

    {
        BRAID_DRIVE                 drive;
        const std::filesystem::path out = runTrial( drive, "cf_tie" );
        const json                  snap = loadJson( out / "a-1.json" );
        int                         dive = 0;

        for( const json& run : snap["runs"] )
            dive += run["dives"].get<bool>() ? 1 : 0;

        BOOST_TEST_MESSAGE( "header: " << snap["counts"].dump() << ", " << dive << " nets dive" );
        BOOST_CHECK_EQUAL( dive, 3 );
        BOOST_CHECK_LE( snap["counts"]["vias"].get<int>(), 8 );
    }
}


/// The job BRAID_JOB names, if any; nothing without it.
BOOST_AUTO_TEST_CASE( Job )
{
    const char* job = std::getenv( "BRAID_JOB" );

    if( !job || !*job )
    {
        BOOST_TEST_MESSAGE( "BraidDrive: BRAID_JOB is not set, nothing to do" );
        return;
    }

    // BRAID_OUT, when set, is the out folder whatever the job says
    const char*                          outEnv = std::getenv( "BRAID_OUT" );
    std::optional<std::filesystem::path> out;

    if( outEnv && *outEnv )
        out = std::filesystem::path( outEnv );

    BRAID_DRIVE drive;
    const bool  ok = drive.Run( std::filesystem::path( job ), out );

    for( const BUNDLE_RECORD& r : drive.Records() )
    {
        BOOST_TEST_MESSAGE( "BraidDrive " << r.name << ": "
                            << ( r.accepted ? "accepted, " + std::to_string( r.tracks )
                                                      + " tracks, " + std::to_string( r.vias )
                                                      + " vias"
                                            : "not accepted" + ( r.why.empty() ? std::string()
                                                                               : ": " + r.why ) ) );
    }

    BOOST_TEST_MESSAGE( "BraidDrive: status in " << ( drive.OutDir() / "status.json" ).string() );
    BOOST_CHECK_MESSAGE( ok, "BraidDrive: " << drive.Error() );
}


/**
 * The worked example of BRAID_DRIVE.md: band A of the 2-layer test board, drawn, edited, undone
 * and accepted, saved and loaded again.
 */
BOOST_AUTO_TEST_CASE( Example )
{
    const std::filesystem::path job =
            std::filesystem::path( KI_TEST::GetPcbnewTestDataDir() ) / "braid_test"
            / "drive_example.json";
    const std::filesystem::path out =
            std::filesystem::temp_directory_path() / "braid_drive_example";

    std::filesystem::remove_all( out );

    BRAID_DRIVE drive;
    BOOST_REQUIRE_MESSAGE( drive.Run( job, out ), drive.Error() );
    BOOST_REQUIRE_EQUAL( drive.Records().size(), 1 );

    const BUNDLE_RECORD& a = drive.Records().front();

    BOOST_CHECK_MESSAGE( a.accepted, "band A not accepted: " << a.why );
    BOOST_CHECK( !a.failed );
    BOOST_CHECK_GT( a.tracks, 0 );
    BOOST_CHECK_GT( a.vias, 0 );

    for( const char* file : { "status.json", "board.svg", "a-drawn.json", "a-drawn.svg",
                              "a-bent.json", "a-undone.json" } )
    {
        BOOST_CHECK_MESSAGE( std::filesystem::exists( out / file ), file << " not written" );
    }

    // The undo took the bend's move back: the spine is the inserted vertex where it went in
    std::ifstream undone( out / "a-undone.json" );
    json          snap = json::parse( undone );
    BOOST_CHECK_EQUAL( snap["spine"].size(), 3 );
    BOOST_CHECK_EQUAL( snap["collisions"]["total"].get<int>(), 0 );
    BOOST_CHECK( !snap["accept"]["refused"].get<bool>() );

    // The saved board loads, with the accepted tracks and vias on the right nets
    BOOST_REQUIRE( !drive.OutBoard().empty() );
    std::unique_ptr<BOARD> saved = KI_TEST::ReadBoardFromFileOrStream( drive.OutBoard().string() );
    BOOST_REQUIRE( saved );

    int tracks = 0;
    int vias = 0;

    for( PCB_TRACK* track : saved->Tracks() )
    {
        const wxString net = track->GetNetname();

        if( !net.StartsWith( wxT( "A" ) ) )
            continue;

        if( track->Type() == PCB_VIA_T )
            vias++;
        else
            tracks++;
    }

    BOOST_CHECK_EQUAL( tracks, a.tracks );
    BOOST_CHECK_EQUAL( vias, a.vias );

    std::filesystem::path pro = drive.OutBoard();
    pro.replace_extension( ".kicad_pro" );
    BOOST_CHECK( std::filesystem::exists( pro ) );
}


/**
 * Peel-offs through the driver: band P of the peel test board (a 10-net bus, three nets leaving
 * on each side), an exit moved, one sent to the end and back, peel-offs off and on, accepted
 * and saved.  qa/data/pcbnew/braid_peel/drive_peel.json.
 */
BOOST_AUTO_TEST_CASE( PeelExample )
{
    const std::filesystem::path job =
            std::filesystem::path( KI_TEST::GetPcbnewTestDataDir() ) / "braid_peel"
            / "drive_peel.json";
    const char*                 outEnv = std::getenv( "BRAID_OUT" );
    const std::filesystem::path out = outEnv && *outEnv
                                              ? std::filesystem::path( outEnv )
                                              : std::filesystem::temp_directory_path()
                                                        / "braid_drive_peel";

    std::filesystem::remove_all( out );

    BRAID_DRIVE drive;
    BOOST_REQUIRE_MESSAGE( drive.Run( job, out ), drive.Error() );
    BOOST_REQUIRE_EQUAL( drive.Records().size(), 1 );

    const BUNDLE_RECORD& p = drive.Records().front();

    BOOST_CHECK_MESSAGE( p.accepted, "band P not accepted: " << p.why );
    BOOST_CHECK( !p.failed );

    auto snap =
            [&]( const std::string& aName )
            {
                std::ifstream in( out / ( aName + ".json" ) );
                return json::parse( in );
            };

    // Drawn: six exits, three a side, in order, every net connected, nothing colliding
    json drawn = snap( "p-drawn" );

    BOOST_REQUIRE_EQUAL( drawn["exits"].size(), 6 );
    BOOST_CHECK_EQUAL( drawn["exits"][0]["net"].get<std::string>(), "P1" );
    BOOST_CHECK_EQUAL( drawn["exits"][0]["side"].get<std::string>(), "left" );
    BOOST_CHECK_EQUAL( drawn["exits"][5]["side"].get<std::string>(), "right" );
    BOOST_CHECK_EQUAL( drawn["connected"]["nets"].get<int>(), 10 );
    BOOST_CHECK_EQUAL( drawn["collisions"]["total"].get<int>(), 0 );
    BOOST_CHECK( drawn["exit_problems"].empty() );
    BOOST_CHECK_GE( drawn["stretches"].size(), 7 );

    // P1 at 20 mm along
    json later = snap( "p-later" );
    BOOST_CHECK_CLOSE( later["exits"][0]["s_mm"].get<double>(), 20.0, 0.1 );

    // P10 to the end: five exits
    BOOST_CHECK_EQUAL( snap( "p-p10-end" )["exits"].size(), 5 );

    // Off: no exits, every net to its pad nearest the spine's end (J2 only has four)
    json off = snap( "p-off" );
    BOOST_CHECK( off["exits"].empty() );

    json final = snap( "p-final" );
    BOOST_CHECK_EQUAL( final["exits"].size(), 6 );
    BOOST_CHECK( !final["accept"]["refused"].get<bool>() );

    BOOST_REQUIRE( !drive.OutBoard().empty() );
    std::unique_ptr<BOARD> saved = KI_TEST::ReadBoardFromFileOrStream( drive.OutBoard().string() );
    BOOST_REQUIRE( saved );

    int tracks = 0;

    for( PCB_TRACK* track : saved->Tracks() )
        tracks += track->GetNetname().StartsWith( wxT( "P" ) ) && track->Type() != PCB_VIA_T;

    BOOST_CHECK_EQUAL( tracks, p.tracks );
    BOOST_TEST_MESSAGE( "peel example saved to " << drive.OutBoard().string() );
}


/**
 * The size steps of the braid panel's parameters: band A of the 2-layer test board, a wider
 * track, a gentler ramp and a larger via, each one edit step (three undone together), the
 * snapshot reporting the sizes used.
 */
BOOST_AUTO_TEST_CASE( SizeSteps )
{
    const std::filesystem::path out =
            std::filesystem::temp_directory_path() / "braid_drive_size_steps";
    const std::filesystem::path board =
            std::filesystem::path( KI_TEST::GetPcbnewTestDataDir() ) / "braid_test"
            / "braid_test.kicad_pcb";

    std::filesystem::remove_all( out );
    std::filesystem::create_directories( out );

    const json spine = json::array( { json::array( { 55, 60.89 } ),
                                      json::array( { 145, 60.89 } ) } );
    const json steps = json::array( { { { "spine", spine } },
                                      { { "snapshot", "a-plain" } },
                                      { { "track_width", 0.25 } },
                                      { { "ramp_slope", 0.4 } },
                                      { { "via_diameter", 0.8 } },
                                      { { "snapshot", "a-sized" } },
                                      { { "track_width", 0.25 } },
                                      { { "undo", 3 } },
                                      { { "snapshot", "a-undone" } } } );
    const json bundle = { { "name", "A" }, { "pads", json::array( { "J1" } ) },
                          { "steps", steps } };
    const json job = { { "board", board.string() }, { "bundles", json::array( { bundle } ) } };

    const std::filesystem::path jobFile = out / "size_steps.json";

    {
        std::ofstream file( jobFile );
        file << job.dump( 2 );
    }

    BRAID_DRIVE drive;
    BOOST_REQUIRE_MESSAGE( drive.Run( jobFile, out ), drive.Error() );
    BOOST_REQUIRE_EQUAL( drive.Records().size(), 1 );

    const BUNDLE_RECORD& a = drive.Records().front();
    BOOST_CHECK_MESSAGE( !a.failed, "a step failed: " << a.why );

    // The second track_width asked for nothing new
    BOOST_CHECK_EQUAL( a.steps[6]["note"].get<std::string>(), "no change" );
    BOOST_CHECK_CLOSE( a.steps[2]["used_mm"].get<double>(), 0.25, 1e-6 );

    auto load =
            [&]( const char* aName )
            {
                std::ifstream in( out / aName );
                return json::parse( in );
            };

    json plain = load( "a-plain.json" );
    json sized = load( "a-sized.json" );
    json undone = load( "a-undone.json" );

    BOOST_CHECK_CLOSE( sized["sizes"]["track_width_mm"].get<double>(), 0.25, 1e-6 );
    BOOST_CHECK_CLOSE( sized["sizes"]["via_diameter_mm"].get<double>(), 0.8, 1e-6 );
    BOOST_CHECK_CLOSE( sized["sizes"]["ramp_slope"].get<double>(), 0.4, 1e-6 );
    BOOST_CHECK_GT( sized["width_mm"]["plain"].get<double>(),
                    plain["width_mm"]["plain"].get<double>() );
    BOOST_CHECK_GT( sized["width_mm"]["pitch_at_vias"].get<double>(),
                    plain["width_mm"]["pitch_at_vias"].get<double>() );

    // Three steps undone: as drawn
    BOOST_CHECK_CLOSE( undone["sizes"]["track_width_mm"].get<double>(),
                       plain["sizes"]["track_width_mm"].get<double>(), 1e-6 );
    BOOST_CHECK_CLOSE( undone["width_mm"]["plain"].get<double>(),
                       plain["width_mm"]["plain"].get<double>(), 1e-6 );
    BOOST_CHECK_CLOSE( undone["sizes"]["ramp_slope"].get<double>(), 1.0, 1e-6 );
}


/**
 * Arcs through the driver, accepted and checked by KiCad's DRC: band A bent over the holes and
 * band B (a reversal: stages, so ramps and crossings) on the 2-layer board, and the peel bus,
 * each job run with arcs on and with arcs off.  With arcs the accepted copper has arc tracks and
 * fewer pieces, the snapshot's "copper" says so, and the DRC finds nothing on the accepted copper
 * (no more errors on the board than the chords give).
 */
BOOST_AUTO_TEST_CASE( ArcsAcceptDrcClean )
{
    struct JOB
    {
        const char* m_name;
        const char* m_folder;
        const char* m_board;
        json        m_bundles;
    };

    auto bundle =
            []( const char* aName, const char* aPads, const json& aSpine )
            {
                return json( { { "name", aName },
                               { "pads", json::array( { aPads } ) },
                               { "spine", aSpine } } );
            };

    const std::vector<JOB> jobs = {
        { "two_layer", "braid_test", "braid_test.kicad_pcb",
          json::array( { bundle( "A", "J1", json::parse( "[[55, 60.89], [86, 60], [106, 65], [145, 60.89]]" ) ),
                         bundle( "B", "J3", json::parse( "[[55, 90.35], [145, 90.35]]" ) ) } ) },
        { "peel", "braid_peel", "braid_peel.kicad_pcb",
          json::array( { bundle( "P", "J1", json::parse( "[[55, 63.43], [189, 63.43]]" ) ) } ) },
    };

    for( const JOB& j : jobs )
    {
        std::map<bool, int>  pieces;
        std::map<bool, int>  arcs;
        std::map<bool, int>  errors;

        for( bool on : { false, true } )
        {
            BOOST_TEST_CONTEXT( j.m_name << ( on ? ", arcs" : ", chords" ) )
            {
                const std::filesystem::path out =
                        std::filesystem::temp_directory_path()
                        / ( std::string( "braid_drive_arcs_" ) + j.m_name + ( on ? "_on" : "_off" ) );
                const std::filesystem::path board =
                        std::filesystem::path( KI_TEST::GetPcbnewTestDataDir() ) / j.m_folder
                        / j.m_board;

                std::filesystem::remove_all( out );
                std::filesystem::create_directories( out );

                json bundles = json::array();

                for( const json& b : j.m_bundles )
                {
                    const json steps = json::array( { { { "spine", b["spine"] } },
                                                      { { "arcs", on } },
                                                      { { "snapshot", b["name"].get<std::string>() } },
                                                      { { "accept", true } },
                                                      { { "drc", true } } } );

                    bundles.push_back( { { "name", b["name"] }, { "pads", b["pads"] },
                                         { "steps", steps } } );
                }

                const json job = { { "board", board.string() },
                                   { "out_board", "out.kicad_pcb" },
                                   { "bundles", bundles } };
                const std::filesystem::path jobFile = out / "arcs.json";

                {
                    std::ofstream file( jobFile );
                    file << job.dump( 2 );
                }

                BRAID_DRIVE drive;
                BOOST_REQUIRE_MESSAGE( drive.Run( jobFile, out ), drive.Error() );

                int ours = 0;
                int total = 0;

                for( const BUNDLE_RECORD& r : drive.Records() )
                {
                    BOOST_CHECK_MESSAGE( r.accepted, r.name << " not accepted: " << r.why );
                    BOOST_REQUIRE_EQUAL( r.steps.size(), 5 );

                    const json& drc = r.steps[4];
                    BOOST_REQUIRE( drc["ok"].get<bool>() );
                    ours += (int) drc["accepted_copper"].size();
                    total = drc["errors"].get<int>();

                    std::ifstream in( out / ( r.name + ".json" ) );
                    const json    snap = json::parse( in );

                    BOOST_CHECK_EQUAL( snap["shape"]["fan"]["arcs"].get<bool>(), on );
                    BOOST_TEST_MESSAGE( j.m_name << " " << r.name << ( on ? " arcs: " : " chords: " )
                                        << snap["copper"].dump() << ", drc " << drc["errors"]
                                        << " errors, " << drc["accepted_copper"].size()
                                        << " on the accepted copper" );
                }

                BOOST_CHECK_EQUAL( ours, 0 );
                errors[on] = total;

                // The saved board: arc tracks with arcs, none without
                std::unique_ptr<BOARD> saved =
                        KI_TEST::ReadBoardFromFileOrStream( drive.OutBoard().string() );
                BOOST_REQUIRE( saved );

                // The bundles' nets are named after them (A1.., B1.., P1..)
                for( PCB_TRACK* track : saved->Tracks() )
                {
                    bool bundleNet = false;

                    for( const BUNDLE_RECORD& r : drive.Records() )
                        bundleNet |= track->GetNetname().StartsWith( wxString( r.name ) );

                    if( !bundleNet )
                        continue;

                    if( track->Type() == PCB_ARC_T )
                        arcs[on]++;

                    if( track->Type() != PCB_VIA_T )
                        pieces[on]++;
                }
            }
        }

        BOOST_TEST_MESSAGE( j.m_name << ": accepted track pieces " << pieces[false]
                            << " as chords, " << pieces[true] << " with arcs (" << arcs[true]
                            << " arcs); drc errors on the board " << errors[false] << " / "
                            << errors[true] );
        BOOST_CHECK_EQUAL( arcs[false], 0 );
        BOOST_CHECK_GT( arcs[true], 0 );
        BOOST_CHECK_LT( pieces[true], pieces[false] );
        BOOST_CHECK_LE( errors[true], errors[false] );
    }
}


/**
 * The shape steps of the braid panel's parameters: band B of the 2-layer test board (a reversal,
 * so it has stages), a larger least bend radius, longer crossings with a lead, and the fans' style
 * and numbers, each one edit step (all undone together), the snapshot reporting them; a bad
 * value fails its step.  The reversal reports the arrival hint.
 */
BOOST_AUTO_TEST_CASE( ShapeSteps )
{
    const std::filesystem::path out =
            std::filesystem::temp_directory_path() / "braid_drive_shape_steps";
    const std::filesystem::path board =
            std::filesystem::path( KI_TEST::GetPcbnewTestDataDir() ) / "braid_test"
            / "braid_test.kicad_pcb";

    std::filesystem::remove_all( out );
    std::filesystem::create_directories( out );

    const json spine = json::array( { json::array( { 55, 90.35 } ),
                                      json::array( { 145, 90.35 } ) } );
    const json steps = json::array( { { { "spine", spine } },
                                      { { "snapshot", "b-plain" } },
                                      { { "min_bend_radius", 5 } },
                                      { { "crossing_slope", 0.45 } },
                                      { { "crossing_lead", 0.5 } },
                                      { { "fan_style", "45" } },
                                      { { "fan_min_radius", 1 } },
                                      { { "fan_stagger", 2.0 } },
                                      { { "fan_handle", 0.4 } },
                                      { { "fan_pad_run", 0.3 } },
                                      { { "snapshot", "b-shaped" } },
                                      { { "undo", 8 } },
                                      { { "snapshot", "b-undone" } },
                                      { { "fan_style", "square" } } } );
    const json bundle = { { "name", "B" }, { "pads", json::array( { "J3" } ) },
                          { "steps", steps } };
    const json job = { { "board", board.string() }, { "bundles", json::array( { bundle } ) } };

    const std::filesystem::path jobFile = out / "shape_steps.json";

    {
        std::ofstream file( jobFile );
        file << job.dump( 2 );
    }

    BRAID_DRIVE drive;
    BOOST_REQUIRE_MESSAGE( drive.Run( jobFile, out ), drive.Error() );
    BOOST_REQUIRE_EQUAL( drive.Records().size(), 1 );

    // The last step, a fan style there is not, fails; every other went through
    const BUNDLE_RECORD& b = drive.Records().front();
    BOOST_CHECK( b.failed );
    BOOST_CHECK_MESSAGE( b.why.find( "fan style" ) != std::string::npos, b.why );
    BOOST_CHECK_CLOSE( b.steps[3]["used"].get<double>(), 0.45, 1e-6 );
    BOOST_CHECK_CLOSE( b.steps[7]["used"].get<double>(), PNS::BRAID_PLACER::MAX_FAN_STAGGER,
                       1e-6 );

    auto load =
            [&]( const char* aName )
            {
                std::ifstream in( out / aName );
                return json::parse( in );
            };

    json plain = load( "b-plain.json" );
    json shaped = load( "b-shaped.json" );
    json undone = load( "b-undone.json" );

    BOOST_CHECK_CLOSE( plain["shape"]["corner_radius_mm"].get<double>(),
                       plain["shape"]["own_bend_radius_mm"].get<double>(), 1e-3 );
    BOOST_CHECK_CLOSE( shaped["shape"]["corner_radius_mm"].get<double>(), 5.0, 1e-6 );
    BOOST_CHECK_CLOSE( shaped["shape"]["crossing_slope"].get<double>(), 0.45, 1e-6 );
    BOOST_CHECK_CLOSE( shaped["shape"]["crossing_lead_mm"].get<double>(), 0.5, 1e-6 );
    BOOST_CHECK_EQUAL( shaped["shape"]["fan"]["style"].get<std::string>(), "45" );
    BOOST_CHECK_CLOSE( shaped["shape"]["fan"]["min_radius_mm"].get<double>(), 1.0, 1e-6 );
    BOOST_CHECK_CLOSE( shaped["shape"]["fan"]["handle"].get<double>(), 0.4, 1e-6 );
    BOOST_CHECK_CLOSE( shaped["shape"]["fan"]["pad_run_mm"].get<double>(), 0.3, 1e-6 );

    // Eight steps undone: as drawn
    BOOST_CHECK_EQUAL( undone["shape"]["fan"]["style"].get<std::string>(), "curved" );
    BOOST_CHECK_CLOSE( undone["shape"]["crossing_slope"].get<double>(),
                       PNS::BRAID_PLACER::MAX_CROSSING_SLOPE, 1e-6 );
    BOOST_CHECK_CLOSE( undone["shape"]["corner_radius_mm"].get<double>(),
                       plain["shape"]["corner_radius_mm"].get<double>(), 1e-6 );
    BOOST_CHECK_EQUAL( undone["via_count"].get<int>(), plain["via_count"].get<int>() );

    // The reversal: arriving at the end pads from the other side would need fewer vias
    BOOST_REQUIRE( !plain["hints"]["arrival"].empty() );
    BOOST_CHECK_LT( plain["hints"]["arrival"][0]["mirrored_vias"].get<int>(),
                    plain["hints"]["arrival"][0]["vias"].get<int>() );
}


/**
 * A layer change of the whole bundle in the edit history: band A of the 2-layer test board, a
 * change at 40 mm, moved to 60 mm, each one edit step; undone they go back one at a time (the
 * very bundle shown before), redone they come again, and "none" is a step too.
 */
BOOST_AUTO_TEST_CASE( LayerChangeSteps )
{
    const std::filesystem::path out =
            std::filesystem::temp_directory_path() / "braid_drive_layer_change_steps";
    const std::filesystem::path board =
            std::filesystem::path( KI_TEST::GetPcbnewTestDataDir() ) / "braid_test"
            / "braid_test.kicad_pcb";

    std::filesystem::remove_all( out );
    std::filesystem::create_directories( out );

    const json spine = json::array( { json::array( { 55, 60.89 } ),
                                      json::array( { 145, 60.89 } ) } );
    const json steps = json::array( { { { "spine", spine } },                         // 0
                                      { { "snapshot", "a-plain" } },                  // 1
                                      { { "layer_change", { { "at", 40 } } } },       // 2
                                      { { "snapshot", "a-40" } },                     // 3
                                      { { "layer_change", { { "at", 60 } } } },       // 4
                                      { { "undo", 1 } },                              // 5
                                      { { "snapshot", "a-undo-1" } },                 // 6
                                      { { "undo", 1 } },                              // 7
                                      { { "snapshot", "a-undo-2" } },                 // 8
                                      { { "redo", 2 } },                              // 9
                                      { { "snapshot", "a-redo" } },                   // 10
                                      { { "layer_change", "none" } },                 // 11
                                      { { "undo", 1 } } } );                          // 12
    const json bundle = { { "name", "A" }, { "pads", json::array( { "J1" } ) },
                          { "steps", steps } };
    const json job = { { "board", board.string() }, { "bundles", json::array( { bundle } ) } };

    const std::filesystem::path jobFile = out / "layer_change_steps.json";

    {
        std::ofstream file( jobFile );
        file << job.dump( 2 );
    }

    BRAID_DRIVE drive;
    BOOST_REQUIRE_MESSAGE( drive.Run( jobFile, out ), drive.Error() );
    BOOST_REQUIRE_EQUAL( drive.Records().size(), 1 );

    const BUNDLE_RECORD& a = drive.Records().front();
    BOOST_CHECK_MESSAGE( !a.failed, "a step failed: " << a.why );

    auto load =
            [&]( const char* aName )
            {
                std::ifstream in( out / aName );
                return json::parse( in );
            };

    json plain = load( "a-plain.json" );
    json at40 = load( "a-40.json" );
    json undo1 = load( "a-undo-1.json" );
    json undo2 = load( "a-undo-2.json" );
    json redo = load( "a-redo.json" );

    BOOST_CHECK( plain["layer_change"]["asked_mm"].is_null() );
    BOOST_CHECK( plain["layer_change"]["s_mm"].is_null() );
    BOOST_CHECK_CLOSE( at40["layer_change"]["asked_mm"].get<double>(), 40.0, 1e-6 );
    BOOST_REQUIRE( !at40["layer_change"]["s_mm"].is_null() );
    BOOST_CHECK_GT( at40["via_count"].get<int>(), plain["via_count"].get<int>() );

    // One undo: back to 40 mm, the very bundle shown then
    BOOST_CHECK_CLOSE( a.steps[5]["layer_change_mm"].get<double>(), 40.0, 1e-6 );
    BOOST_CHECK_CLOSE( undo1["layer_change"]["asked_mm"].get<double>(), 40.0, 1e-6 );
    BOOST_CHECK_EQUAL( undo1["via_count"].get<int>(), at40["via_count"].get<int>() );
    BOOST_CHECK_CLOSE( undo1["layer_change"]["s_mm"].get<double>(),
                       at40["layer_change"]["s_mm"].get<double>(), 1e-6 );

    // Two: no change, as drawn
    BOOST_CHECK( a.steps[7]["layer_change_mm"].is_null() );
    BOOST_CHECK( undo2["layer_change"]["asked_mm"].is_null() );
    BOOST_CHECK( undo2["layer_change"]["s_mm"].is_null() );
    BOOST_CHECK_EQUAL( undo2["via_count"].get<int>(), plain["via_count"].get<int>() );

    // Redone: at 60 mm again
    BOOST_CHECK_CLOSE( redo["layer_change"]["asked_mm"].get<double>(), 60.0, 1e-6 );

    // Taken away, and that undone
    BOOST_CHECK_CLOSE( a.steps[12]["layer_change_mm"].get<double>(), 60.0, 1e-6 );
}


// ---- Braids: an accepted bundle as a generator (PCB_BRAID) ----


/// A job of qa/data/pcbnew/braid_test run into a temporary folder.
static std::filesystem::path runBraidJob( BRAID_DRIVE& aDrive, const std::string& aJob )
{
    const std::filesystem::path job =
            std::filesystem::path( KI_TEST::GetPcbnewTestDataDir() ) / "braid_test" / ( aJob + ".json" );
    const std::filesystem::path out =
            std::filesystem::temp_directory_path() / ( "braid_job_" + aJob );

    std::filesystem::remove_all( out );
    BOOST_REQUIRE_MESSAGE( aDrive.Run( job, out ), aDrive.Error() );
    return out;
}


/// A step's result in status.json by bundle and step index.
static json stepResult( const std::filesystem::path& aOut, int aBundle, int aStep )
{
    return loadJson( aOut / "status.json" )["bundles"][aBundle]["steps"][aStep];
}


static PCB_BRAID* onlyBraid( BOARD* aBoard )
{
    PCB_BRAID* found = nullptr;
    int        count = 0;

    for( PCB_GENERATOR* gen : aBoard->Generators() )
    {
        if( PCB_BRAID* braid = dynamic_cast<PCB_BRAID*>( gen ) )
        {
            found = braid;
            count++;
        }
    }

    BOOST_CHECK_EQUAL( count, 1 );
    return found;
}


/**
 * Accepted, built again with nothing changed (the same copper: no change), edited again and
 * accepted (new copper, the same braid), built again (no change).  One braid on the board all
 * along, and its members are the accepted copper.
 */
BOOST_AUTO_TEST_CASE( BraidReopenEditAccept )
{
    BRAID_DRIVE                 drive;
    const std::filesystem::path out = runBraidJob( drive, "drive_braid" );

    BOOST_REQUIRE_EQUAL( drive.Records().size(), 2 );
    BOOST_CHECK_MESSAGE( drive.Records()[0].accepted, drive.Records()[0].why );
    BOOST_CHECK_MESSAGE( drive.Records()[1].accepted, drive.Records()[1].why );
    BOOST_REQUIRE_EQUAL( drive.Braids().size(), 1 );

    const json accepted = stepResult( out, 0, 2 );
    const json regen = stepResult( out, 0, 3 );
    const json edited = stepResult( out, 1, 4 );
    const json regen2 = stepResult( out, 1, 5 );

    BOOST_CHECK_EQUAL( accepted["braid"]["status"].get<std::string>(), "ok" );
    BOOST_CHECK_EQUAL( accepted["braid"]["reached"].get<int>(), 8 );
    BOOST_CHECK( regen["regenerated"][0]["rebuilt"].get<bool>() );
    BOOST_CHECK( !regen["regenerated"][0]["changed"].get<bool>() );
    BOOST_CHECK( !regen2["regenerated"][0]["changed"].get<bool>() );
    BOOST_CHECK_EQUAL( regen["regenerated"][0]["digest"].get<std::string>(),
                       accepted["braid"]["digest"].get<std::string>() );

    // The edit changed the copper, in place: the same braid, its members the new copper
    BOOST_CHECK_NE( edited["braid"]["digest"].get<std::string>(),
                    accepted["braid"]["digest"].get<std::string>() );
    BOOST_CHECK_EQUAL( edited["braid"]["uuid"].get<std::string>(),
                       accepted["braid"]["uuid"].get<std::string>() );
    BOOST_CHECK_EQUAL( edited["braid"]["members"].get<int>(),
                       edited["tracks"].get<int>() + edited["vias"].get<int>() );
    BOOST_CHECK_EQUAL( edited["braid"]["spine"].size(), 3 );

    // The reopened bundle was the accepted one: its spine and plan, nothing in the way
    const json reopened = loadJson( out / "a-reopened.json" );

    BOOST_CHECK_EQUAL( reopened["spine"].size(), 2 );
    BOOST_CHECK_EQUAL( reopened["collisions"]["total"].get<int>(), 0 );
    BOOST_CHECK( !reopened["accept"]["refused"].get<bool>() );
    BOOST_CHECK_EQUAL( reopened["via_count"].get<int>(), loadJson( out / "a-drawn.json" )["via_count"].get<int>() );

    // Every board track of the bundle's nets is the braid's
    PCB_BRAID* braid = onlyBraid( drive.Board() );
    BOOST_REQUIRE( braid );

    int bandA = 0;

    for( PCB_TRACK* track : drive.Board()->Tracks() )
    {
        if( track->GetNetname().StartsWith( wxT( "A" ) ) )
        {
            bandA++;
            BOOST_CHECK( track->GetParentGroup() == braid );
        }
    }

    BOOST_CHECK_EQUAL( bandA, (int) braid->GetItems().size() );
}


/**
 * A committed braid is selected by clicking its copper: its members are a generator's, never
 * selectable on their own, so the braid answers the hit tests for them (the group base hit
 * nothing, and a braid once accepted could not be clicked, boxed or reopened): a point on a
 * member track hits it (as GENERAL_COLLECTOR asks under the cursor; the collector itself needs
 * a GAL), a box round it contains it, and it is in the view on its copper layers (VIEW::Query
 * skips the anchor layer alone).
 */
BOOST_AUTO_TEST_CASE( BraidHitsWhereItsCopperIs )
{
    BRAID_DRIVE drive;
    runBraidJob( drive, "drive_braid" );

    PCB_BRAID* braid = onlyBraid( drive.Board() );
    BOOST_REQUIRE( braid );
    BOOST_REQUIRE( !braid->GetItems().empty() );

    PCB_TRACK* member = nullptr;

    for( BOARD_ITEM* item : braid->GetBoardItems() )
    {
        if( item->Type() == PCB_TRACE_T )
        {
            member = static_cast<PCB_TRACK*>( item );
            break;
        }
    }

    BOOST_REQUIRE( member );

    const VECTOR2I on = ( member->GetStart() + member->GetEnd() ) / 2;
    const BOX2I    box = braid->GetBoundingBox();

    BOOST_CHECK( braid->HitTest( on, 0 ) );
    BOOST_CHECK( !braid->HitTest( box.GetEnd() + VECTOR2I( pcbIUScale.mmToIU( 5 ), 0 ), 0 ) );
    BOOST_CHECK( braid->HitTest( box.GetInflated( pcbIUScale.mmToIU( 1 ) ), true, 0 ) );
    BOOST_CHECK( braid->HitTest( BOX2I( on - VECTOR2I( 10, 10 ), VECTOR2I( 20, 20 ) ), false, 0 ) );
    BOOST_CHECK( braid->ViewBBox() == box );

    std::vector<int> layers = braid->ViewGetLayers();
    BOOST_CHECK( std::find( layers.begin(), layers.end(), (int) member->GetLayer() )
                 != layers.end() );

    BOOST_CHECK( braid->IsSelectableAsConnected() );
}


/**
 * A pin swap at the start pads (A1 and A2 trade J1's pads 1 and 2, as Update PCB from schematic
 * would): the braid builds itself again, a new plan from the pads' nets, the spine kept, and
 * every start pad reaches its net's destination through copper of its own net.
 */
BOOST_AUTO_TEST_CASE( BraidPinSwap )
{
    BRAID_DRIVE                 drive;
    const std::filesystem::path out = runBraidJob( drive, "drive_braid" );
    const json                  swap = stepResult( out, 1, 6 );

    BOOST_REQUIRE_EQUAL( swap["braids_checked"].size(), 1 );
    BOOST_CHECK( swap["braids_checked"][0]["rebuilt"].get<bool>() );
    BOOST_CHECK( swap["braids_checked"][0]["changed"].get<bool>() );

    const json braid = loadJson( out / "status.json" )["braids"][0];

    BOOST_CHECK_EQUAL( braid["status"].get<std::string>(), "ok" );
    BOOST_CHECK_EQUAL( braid["reached"].get<int>(), 8 );
    BOOST_CHECK_EQUAL( braid["spine"].size(), 3 );

    for( const json& pad : braid["start_pads"] )
    {
        BOOST_CHECK_MESSAGE( pad["reaches"].get<bool>(), pad.dump() );

        if( pad["pad"].get<std::string>() == "J1.1" )
        {
            BOOST_CHECK_EQUAL( pad["net"].get<std::string>(), "A2" );
            BOOST_CHECK_EQUAL( pad["to"].get<std::string>(), "J2.3" );
        }
    }

    // No braid copper of one net touches a pad of another: every track of a braid net that
    // touches a J1 pad is on that pad's net
    PCB_BRAID* b = onlyBraid( drive.Board() );
    BOOST_REQUIRE( b );

    FOOTPRINT* j1 = drive.Board()->FindFootprintByReference( wxT( "J1" ) );
    BOOST_REQUIRE( j1 );

    for( BOARD_ITEM* item : b->Copper() )
    {
        PCB_TRACK* track = static_cast<PCB_TRACK*>( item );

        for( PAD* pad : j1->Pads() )
        {
            for( const VECTOR2I& end : { track->GetStart(), track->GetEnd() } )
            {
                if( item->Type() != PCB_VIA_T && pad->HitTest( end ) )
                    BOOST_CHECK_EQUAL( track->GetNetname(), pad->GetNetname() );
            }
        }
    }
}


/**
 * Saved and loaded again: the same definition and the same copper, one braid.  In the file it is
 * a plain group with its definition in a custom property; read by a KiCad that does not know the
 * braid (the property under another name here), it is a group of the same copper and the
 * property is kept when saved.
 */
BOOST_AUTO_TEST_CASE( BraidSaveLoad )
{
    BRAID_DRIVE drive;
    runBraidJob( drive, "drive_braid" );

    BOOST_REQUIRE_EQUAL( drive.Braids().size(), 1 );

    PCB_BRAID*        before = drive.Braids().front();
    const std::string definition = before->ToJson();
    const std::string copper = PCB_BRAID::CopperDigest( before->Copper() );

    std::unique_ptr<BOARD> saved = KI_TEST::ReadBoardFromFileOrStream( drive.OutBoard().string() );
    BOOST_REQUIRE( saved );

    PCB_BRAID* after = onlyBraid( saved.get() );
    BOOST_REQUIRE( after );

    BOOST_CHECK_EQUAL( after->m_Uuid.AsString(), before->m_Uuid.AsString() );
    BOOST_CHECK_EQUAL( after->GetName(), before->GetName() );
    BOOST_CHECK_EQUAL( after->ToJson(), definition );
    BOOST_CHECK_EQUAL( PCB_BRAID::CopperDigest( after->Copper() ), copper );
    BOOST_CHECK_EQUAL( after->GetItems().size(), before->GetItems().size() );
    BOOST_CHECK( !after->PadsChanged( saved.get() ) );

    // In the file: a group, no generated item
    std::ifstream in( drive.OutBoard() );
    std::string   text( ( std::istreambuf_iterator<char>( in ) ), std::istreambuf_iterator<char>() );

    BOOST_CHECK( text.find( "(generated" ) == std::string::npos );
    BOOST_CHECK( text.find( "(group \"A\"" ) != std::string::npos );
    BOOST_CHECK( text.find( "(custom_property \"kicad_braid\"" ) != std::string::npos );

    // As a KiCad without the braid reads it: a plain group of the same copper, the property kept
    const std::string           renamed = "(custom_property \"kicad_braid_unknown\"";
    std::string                 stock = text;
    const size_t                at = stock.find( "(custom_property \"kicad_braid\"" );
    const std::filesystem::path stockPath = drive.OutDir() / "as_stock.kicad_pcb";

    stock.replace( at, std::string( "(custom_property \"kicad_braid\"" ).size(), renamed );
    std::ofstream( stockPath ) << stock;

    std::unique_ptr<BOARD> plain = KI_TEST::ReadBoardFromFileOrStream( stockPath.string() );
    BOOST_REQUIRE( plain );
    BOOST_CHECK( plain->Generators().empty() );
    BOOST_REQUIRE_EQUAL( plain->Groups().size(), 1 );

    PCB_GROUP* group = plain->Groups().front();

    BOOST_CHECK_EQUAL( group->GetName(), wxString( wxT( "A" ) ) );
    BOOST_CHECK_EQUAL( group->GetItems().size(), before->GetItems().size() );
    BOOST_CHECK( group->GetCustomProperties().count( wxT( "kicad_braid_unknown" ) ) == 1 );

    std::vector<BOARD_ITEM*> members;

    for( EDA_ITEM* item : group->GetItems() )
        members.push_back( static_cast<BOARD_ITEM*>( item ) );

    BOOST_CHECK_EQUAL( PCB_BRAID::CopperDigest( members ), copper );
}


/**
 * The braid's pads change under it: J2 moved (built again to the pads where they are now), then
 * a start pad deleted (A1 would be left out: the old copper is kept, untouched, and the braid
 * needs attention, saying why; an Update leaves it so; the reason is saved with it).
 */
BOOST_AUTO_TEST_CASE( BraidNeedsAttention )
{
    BRAID_DRIVE                 drive;
    const std::filesystem::path out = runBraidJob( drive, "drive_braid_attention" );

    const json moved = stepResult( out, 0, 2 );
    const json deleted = stepResult( out, 0, 3 );
    const json regen = stepResult( out, 0, 4 );

    BOOST_CHECK( moved["braids_checked"][0]["rebuilt"].get<bool>() );
    BOOST_CHECK( moved["braids_checked"][0]["changed"].get<bool>() );

    BOOST_CHECK( !deleted["braids_checked"][0]["rebuilt"].get<bool>() );
    BOOST_CHECK( deleted["braids_checked"][0]["why"].get<std::string>().find( "A1" ) != std::string::npos );
    BOOST_CHECK_EQUAL( deleted["braids_checked"][0]["digest"].get<std::string>(),
                       moved["braids_checked"][0]["digest"].get<std::string>() );

    BOOST_CHECK( !regen["regenerated"][0]["rebuilt"].get<bool>() );
    BOOST_CHECK_EQUAL( regen["regenerated"][0]["digest"].get<std::string>(),
                       moved["braids_checked"][0]["digest"].get<std::string>() );

    const json braid = loadJson( out / "status.json" )["braids"][0];

    BOOST_CHECK_EQUAL( braid["status"].get<std::string>(), "attention" );
    BOOST_CHECK( braid["attention"].get<std::string>().find( "A1" ) != std::string::npos );

    // Not tried again until something changes
    BOOST_REQUIRE_EQUAL( drive.Braids().size(), 1 );
    BOOST_CHECK( !drive.Braids().front()->PadsChanged( drive.Board() ) );

    std::unique_ptr<BOARD> saved = KI_TEST::ReadBoardFromFileOrStream( drive.OutBoard().string() );
    BOOST_REQUIRE( saved );

    PCB_BRAID* after = onlyBraid( saved.get() );
    BOOST_REQUIRE( after );
    BOOST_CHECK( after->NeedsAttention() );
    BOOST_CHECK( after->Attention() == drive.Braids().front()->Attention() );
}


/**
 * Undo and redo of an edit session as KiCad's undo does them for a generator (the commit's
 * copy swapped back in, BOARD_ITEM::SwapItemData()): the braid gets its copper and definition
 * back, the members name it again; redo the same the other way.
 */
BOOST_AUTO_TEST_CASE( BraidUndoRedoSwap )
{
    BOARD board;

    auto track =
            [&]( int aX )
            {
                PCB_TRACK* t = new PCB_TRACK( &board );
                t->SetStart( VECTOR2I( aX, 0 ) );
                t->SetEnd( VECTOR2I( aX, 1000000 ) );
                t->SetWidth( 200000 );
                board.Add( t );
                return t;
            };

    PCB_TRACK* old1 = track( 0 );
    PCB_TRACK* old2 = track( 1000000 );
    PCB_TRACK* made = track( 2000000 );

    PCB_BRAID* braid = new PCB_BRAID( &board );
    braid->SetName( wxT( "A" ) );
    BOOST_REQUIRE( braid->FromJson( R"({"spine": [[0, 0], [1000000, 1000000]]})" ) );
    board.Add( braid );
    braid->AddItem( old1 );
    braid->AddItem( old2 );

    // What BOARD_COMMIT::Modify() keeps of it when an edit session begins
    std::unique_ptr<BOARD_ITEM> image( static_cast<BOARD_ITEM*>( braid->Clone() ) );

    // The edit: the copper replaced, the definition changed
    braid->RemoveItem( old1 );
    braid->RemoveItem( old2 );
    braid->AddItem( made );
    BOOST_REQUIRE( braid->FromJson( R"({"spine": [[0, 0], [2000000, 2000000]]})" ) );

    // Undo
    braid->SwapItemData( image.get() );

    BOOST_CHECK_EQUAL( braid->GetItems().size(), 2 );
    BOOST_CHECK( braid->GetItems().count( old1 ) && braid->GetItems().count( old2 ) );
    BOOST_CHECK( old1->GetParentGroup() == braid && old2->GetParentGroup() == braid );
    BOOST_CHECK( braid->Spine().back() == VECTOR2I( 1000000, 1000000 ) );
    BOOST_CHECK_EQUAL( braid->GetName(), wxString( wxT( "A" ) ) );

    // Redo
    braid->SwapItemData( image.get() );

    BOOST_CHECK_EQUAL( braid->GetItems().size(), 1 );
    BOOST_CHECK( braid->GetItems().count( made ) );
    BOOST_CHECK( made->GetParentGroup() == braid );
    BOOST_CHECK( braid->Spine().back() == VECTOR2I( 2000000, 2000000 ) );
}


BOOST_AUTO_TEST_SUITE_END()
