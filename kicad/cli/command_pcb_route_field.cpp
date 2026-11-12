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

CLI::PCB_ROUTE_FIELD_COMMAND::PCB_ROUTE_FIELD_COMMAND() :
        COMMAND( "route-field" )
{
    addCommonArgs( true, true, IO_TYPE::FILE, IO_TYPE::FILE );

    m_argParser.add_description( UTF8STDSTR(
            _( "Routes a board with Route Field, without a window: the field's hubs and strokes "
               "from a field file (or the field saved in the board), the routed board written to "
               "the output (default <board>-routed.kicad_pcb), KiCad's DRC run on it with the "
               "zones refilled.  Needs F.Cu for parts, an inner ground plane, an inner lane "
               "layer and B.Cu for hops.  Exit 0 when planned and written, even with nets left "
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
