/*
 * This program source code file is part of KiCad, a free EDA CAD application.
 *
 * Copyright The KiCad Developers, see AUTHORS.txt for contributors.
 *
 * This program is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or (at your
 * option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#include "command_pcb_route_field.h"
#include "jobs/job_pcb_route_field.h"
#include "cli/exit_codes.h"
#include <string_utils.h>
#include <wx/crt.h>
#include <wx/file.h>

#define ARG_FIELD "--field"
#define ARG_REPORT "--report"
#define ARG_PLAN "--plan"
#define ARG_SCENE "--scene"
#define ARG_OVERWRITE_INPUT "--overwrite-input"
#define ARG_SAVE_FIELD "--save-field"
#define ARG_STRICT "--strict"
#define ARG_NO_MOVE_PARTS "--no-move-parts"
#define ARG_STACK "--stack"
#define ARG_POWER_NET "--power-net"
#define ARG_PLANE_NETS "--plane-nets"
#define ARG_TRACK_NETS "--track-nets"
#define ARG_PLANE_GROW "--plane-grow"
#define ARG_PLANE_NECK "--plane-neck"
#define ARG_PLANE_MIN_WIDTH "--plane-min-width"
#define ARG_PLANE_BACKGROUND_WIDTH "--plane-background-width"
#define ARG_PLANE_BRIDGE "--plane-bridge"
#define ARG_PLANE_SLIVER "--plane-sliver"
#define ARG_PLANE_CLOSE "--plane-close"
#define ARG_PLANE_ANTIPAD_GAP "--plane-antipad-gap"
#define ARG_KEEP_BACK_CLEAR "--keep-back-clear"
#define ARG_PROGRESS "--progress"
#define ARG_BUDGET "--budget"

CLI::PCB_ROUTE_FIELD_COMMAND::PCB_ROUTE_FIELD_COMMAND() :
        COMMAND( "route-field" )
{
    addCommonArgs( true, true, IO_TYPE::FILE, IO_TYPE::FILE );

    m_argParser.add_description( UTF8STDSTR(
            _( "Routes a board with Route Field, without a window: the field's hubs and strokes "
               "from a field file (or the field saved in the board), the routed board written to "
               "the output (default <board>-routed.kicad_pcb), KiCad's DRC run on it with the "
               "zones refilled.  Needs four copper layers: F.Cu for parts, an inner ground "
               "plane, and lanes on In2 with hops on B.Cu, or (--stack power-plane) a power plane "
               "on In2 with lanes on B.Cu and hops on F.Cu.  Exit 0 when planned and written, even with nets left "
               "out (see --strict)." ) ) );

    m_argParser.add_argument( "-f", ARG_FIELD )
            .default_value( std::string() )
            .help( UTF8STDSTR( _( "Field description JSON (version 3, points in mm); without it "
                                  "the field saved in the board is routed" ) ) )
            .metavar( "FIELD_FILE" );

    m_argParser.add_argument( ARG_REPORT )
            .default_value( std::string() )
            .help( UTF8STDSTR( _( "Write a JSON report: connections per class, left-out nets, "
                                  "problems, plane, timing, DRC" ) ) )
            .metavar( "REPORT_FILE" );

    m_argParser.add_argument( ARG_PLAN )
            .default_value( std::string() )
            .help( UTF8STDSTR( _( "Write the field engine's plan JSON" ) ) )
            .metavar( "PLAN_FILE" );

    m_argParser.add_argument( ARG_SCENE )
            .default_value( std::string() )
            .help( UTF8STDSTR( _( "Write the exact scene the engine planned (replayable)" ) ) )
            .metavar( "SCENE_FILE" );

    m_argParser.add_argument( ARG_OVERWRITE_INPUT )
            .help( UTF8STDSTR( _( "Allow the output to be the input board (it is overwritten)" ) ) )
            .flag();

    m_argParser.add_argument( ARG_SAVE_FIELD )
            .help( UTF8STDSTR( _( "Keep the field (its shapes with its copper) in the output "
                                  "board, as the tool does, so the editor shows the shapes" ) ) )
            .flag();

    m_argParser.add_argument( ARG_STRICT )
            .help( UTF8STDSTR( _( "Exit nonzero when nets are left out, DRC finds errors, or "
                                  "the field's nets are unconnected" ) ) )
            .flag();

    m_argParser.add_argument( ARG_NO_MOVE_PARTS )
            .help( UTF8STDSTR( _( "Leave every part where it is.  Without it, when a net would "
                                  "be left out the planner may move a small part near it (3 or "
                                  "fewer surface pads, not locked) 0.5 to 2 mm; the moves are in "
                                  "the output board and listed in the report" ) ) )
            .flag();

    m_argParser.add_argument( ARG_STACK )
            .default_value( std::string() )
            .help( UTF8STDSTR( _( "The layer stack: lanes-in2 (lanes on In2, hops on B.Cu, every "
                                  "rail routed) or power-plane (hops on F.Cu, lanes on B.Cu, In2 "
                                  "a plane for one rail; its zone is added when the board has "
                                  "none).  Default: the field's setting, else power-plane when an "
                                  "inner layer holds a zone of a net other than ground, else "
                                  "lanes-in2" ) ) )
            .metavar( "STACK" );

    m_argParser.add_argument( ARG_POWER_NET )
            .default_value( std::string() )
            .help( UTF8STDSTR( _( "The power plane's rail (power-plane stack).  Default: the net of "
                                  "the zone already on the plane's layer, else the rail with the "
                                  "most pads" ) ) )
            .metavar( "NET" );

    m_argParser.add_argument( ARG_PLANE_NETS )
            .default_value( std::string() )
            .help( UTF8STDSTR( _( "Rails given a region of the power layer (power-plane stack), "
                                  "comma separated, whatever the planner's rule says.  Default: "
                                  "the field's setting, else the rule: rails at least four lane "
                                  "pitches wide and rails with 8 or more pads" ) ) )
            .metavar( "NET,NET" );

    m_argParser.add_argument( ARG_TRACK_NETS )
            .default_value( std::string() )
            .help( UTF8STDSTR( _( "Rails routed as tracks, never a region of the power layer "
                                  "(power-plane stack), comma separated.  Default: the field's "
                                  "setting" ) ) )
            .metavar( "NET,NET" );

    m_argParser.add_argument( ARG_PLANE_GROW )
            .default_value( std::string() )
            .help( UTF8STDSTR( _( "How far (mm) each region of the power layer grows past its "
                                  "corridors and vias into the free layer (power-plane stack), or "
                                  "\"fill\": as far as it reaches (a negative number is the "
                                  "same).  Default: the field's setting, 3" ) ) )
            .metavar( "MM|fill" );

    m_argParser.add_argument( ARG_PLANE_NECK )
            .default_value( 0.0 )
            .scan<'g', double>()
            .help( UTF8STDSTR( _( "A region's least width where its corridors neck past "
                                  "through-hole pads and holes, mm.  Default: the field's "
                                  "setting, 0.3" ) ) )
            .metavar( "MM" );

    m_argParser.add_argument( ARG_PLANE_MIN_WIDTH )
            .default_value( 0.0 )
            .scan<'g', double>()
            .help( UTF8STDSTR( _( "The power layer's zones' least width (their minimum "
                                  "thickness), mm; the planner's self-check fills with it.  "
                                  "Default: the field's setting, 0.2" ) ) )
            .metavar( "MM" );

    m_argParser.add_argument( ARG_PLANE_BACKGROUND_WIDTH )
            .default_value( -1.0 )
            .scan<'g', double>()
            .help( UTF8STDSTR( _( "The power layer's background keeps corridors this wide (or its "
                                  "rail's width, if wider) to every via of its, free of regions, "
                                  "mm.  Default: the field's setting, 1" ) ) )
            .metavar( "MM" );

    m_argParser.add_argument( ARG_PLANE_BRIDGE )
            .default_value( -1.0 )
            .scan<'g', double>()
            .help( UTF8STDSTR( _( "The least copper width a plane of the power layer joins by "
                                  "where room is short (a margin over --plane-min-width), mm.  "
                                  "Default: the field's setting, 0.4" ) ) )
            .metavar( "MM" );

    m_argParser.add_argument( ARG_PLANE_SLIVER )
            .default_value( -1.0 )
            .scan<'g', double>()
            .help( UTF8STDSTR( _( "Background narrower than this beside a region, and background "
                                  "none of its vias reaches, is given to the region, mm.  "
                                  "Default: the field's setting, 1" ) ) )
            .metavar( "MM" );

    m_argParser.add_argument( ARG_PLANE_CLOSE )
            .default_value( -1.0 )
            .scan<'g', double>()
            .help( UTF8STDSTR( _( "A region's concave bays up to this radius are filled (compact "
                                  "pours), mm; 0: off.  Default: the field's setting, 4" ) ) )
            .metavar( "MM" );

    m_argParser.add_argument( ARG_PLANE_ANTIPAD_GAP )
            .default_value( -1.0 )
            .scan<'g', double>()
            .help( UTF8STDSTR( _( "On the power-plane stack, the router keeps two vias' antipads "
                                  "(or a via's and a through-hole pad's) out of the band where "
                                  "KiCad's fill would leave a neck, up to this gap (0.22 does), "
                                  "mm; 0: off (the planner plugs the gap with a hole instead).  "
                                  "Default: the field's setting, 0" ) ) )
            .metavar( "MM" );

    m_argParser.add_argument( ARG_KEEP_BACK_CLEAR )
            .help( UTF8STDSTR( _( "Keep the courtyards of parts on the back clear of other "
                                  "nets' copper on the back layer and of vias (costly on a "
                                  "board with many back parts).  Default: the field's setting, "
                                  "off" ) ) )
            .flag();

    m_argParser.add_argument( ARG_PROGRESS )
            .help( UTF8STDSTR( _( "Print the planner's stages to stderr as they pass: "
                                  "\"progress STAGE LANDED OF SECONDS\" (connections landed so "
                                  "far, of all, seconds into the plan)" ) ) )
            .flag();

    m_argParser.add_argument( ARG_BUDGET )
            .default_value( 0.0 )
            .scan<'g', double>()
            .help( UTF8STDSTR( _( "A wall-clock budget for the plan, seconds: at the budget the "
                                  "best plan so far is routed and the stages not run are "
                                  "reported (\"skipped\").  Default 0: none (the editor's "
                                  "own budget setting is not used here)" ) ) )
            .metavar( "SECONDS" );
}


int CLI::PCB_ROUTE_FIELD_COMMAND::doPerform( KIWAY& aKiway )
{
    std::unique_ptr<JOB_PCB_ROUTE_FIELD> job = std::make_unique<JOB_PCB_ROUTE_FIELD>();

    job->m_filename = m_argInput;
    job->m_outputBoard = m_argOutput;
    job->m_fieldFile = From_UTF8( m_argParser.get<std::string>( ARG_FIELD ).c_str() );
    job->m_reportPath = From_UTF8( m_argParser.get<std::string>( ARG_REPORT ).c_str() );
    job->m_planPath = From_UTF8( m_argParser.get<std::string>( ARG_PLAN ).c_str() );
    job->m_scenePath = From_UTF8( m_argParser.get<std::string>( ARG_SCENE ).c_str() );
    job->m_overwriteInput = m_argParser.get<bool>( ARG_OVERWRITE_INPUT );
    job->m_saveField = m_argParser.get<bool>( ARG_SAVE_FIELD );
    job->m_strict = m_argParser.get<bool>( ARG_STRICT );
    job->m_noMoveParts = m_argParser.get<bool>( ARG_NO_MOVE_PARTS );
    job->m_stack = From_UTF8( m_argParser.get<std::string>( ARG_STACK ).c_str() );
    job->m_powerNet = From_UTF8( m_argParser.get<std::string>( ARG_POWER_NET ).c_str() );
    job->m_planeNets = From_UTF8( m_argParser.get<std::string>( ARG_PLANE_NETS ).c_str() );
    job->m_trackNets = From_UTF8( m_argParser.get<std::string>( ARG_TRACK_NETS ).c_str() );
    job->m_planeGrow = From_UTF8( m_argParser.get<std::string>( ARG_PLANE_GROW ).c_str() );
    job->m_planeNeck = m_argParser.get<double>( ARG_PLANE_NECK );
    job->m_planeMinWidth = m_argParser.get<double>( ARG_PLANE_MIN_WIDTH );
    job->m_planeBackgroundWidth = m_argParser.get<double>( ARG_PLANE_BACKGROUND_WIDTH );
    job->m_planeBridge = m_argParser.get<double>( ARG_PLANE_BRIDGE );
    job->m_planeSliver = m_argParser.get<double>( ARG_PLANE_SLIVER );
    job->m_planeClose = m_argParser.get<double>( ARG_PLANE_CLOSE );
    job->m_planeAntipadGap = m_argParser.get<double>( ARG_PLANE_ANTIPAD_GAP );
    job->m_keepBackClear = m_argParser.get<bool>( ARG_KEEP_BACK_CLEAR );
    job->m_progress = m_argParser.get<bool>( ARG_PROGRESS );
    job->m_budget = m_argParser.get<double>( ARG_BUDGET );

    if( job->m_budget < 0 )
    {
        wxFprintf( stderr, _( "--budget is 0 (none) or more seconds\n" ) );
        return EXIT_CODES::ERR_ARGS;
    }

    {
        double grow = 0;

        if( !job->m_planeGrow.IsEmpty() && job->m_planeGrow != wxS( "fill" )
            && !job->m_planeGrow.ToCDouble( &grow ) )
        {
            wxFprintf( stderr, _( "--plane-grow is a length in mm or \"fill\"\n" ) );
            return EXIT_CODES::ERR_ARGS;
        }
    }

    if( job->m_planeNeck < 0 || job->m_planeMinWidth < 0 )
    {
        wxFprintf( stderr, _( "--plane-neck and --plane-min-width are lengths in mm\n" ) );
        return EXIT_CODES::ERR_ARGS;
    }

    // the five below default to -1 (the field's setting); a length given is 0 or more
    for( double v : { job->m_planeBackgroundWidth, job->m_planeBridge, job->m_planeSliver,
                      job->m_planeClose, job->m_planeAntipadGap } )
    {
        if( v < 0 && v != -1.0 )
        {
            wxFprintf( stderr, _( "--plane-background-width, --plane-bridge, --plane-sliver, "
                                  "--plane-close and --plane-antipad-gap are lengths in mm\n" ) );
            return EXIT_CODES::ERR_ARGS;
        }
    }

    if( job->m_planeBackgroundWidth == 0 || job->m_planeBridge == 0 )
    {
        wxFprintf( stderr, _( "--plane-background-width and --plane-bridge are more than 0\n" ) );
        return EXIT_CODES::ERR_ARGS;
    }

    if( !job->m_stack.IsEmpty() && job->m_stack != wxS( "lanes-in2" )
        && job->m_stack != wxS( "power-plane" ) )
    {
        wxFprintf( stderr, _( "--stack is lanes-in2 or power-plane\n" ) );
        return EXIT_CODES::ERR_ARGS;
    }

    if( !wxFile::Exists( job->m_filename ) )
    {
        wxFprintf( stderr, _( "Board file does not exist or is not accessible\n" ) );
        return EXIT_CODES::ERR_INVALID_INPUT_FILE;
    }

    if( !job->m_fieldFile.IsEmpty() && !wxFile::Exists( job->m_fieldFile ) )
    {
        wxFprintf( stderr, _( "Field file does not exist or is not accessible\n" ) );
        return EXIT_CODES::ERR_INVALID_INPUT_FILE;
    }

    return aKiway.ProcessJob( KIWAY::FACE_PCB, job.get() );
}
