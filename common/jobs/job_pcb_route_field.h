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

#ifndef JOB_PCB_ROUTE_FIELD_H
#define JOB_PCB_ROUTE_FIELD_H

#include <kicommon.h>
#include "job.h"

/**
 * Route Field without its window (kicad-cli pcb route-field): a board and a field description
 * in, the routed board, a JSON report and optionally the core's plan and scene out.
 */
class KICOMMON_API JOB_PCB_ROUTE_FIELD : public JOB
{
public:
    JOB_PCB_ROUTE_FIELD();

    wxString m_filename;         ///< The board.
    wxString m_fieldFile;        ///< The field description (JSON); empty: the board's own field.
    wxString m_outputBoard;      ///< The routed board; empty: <board>-routed.kicad_pcb beside it.
    wxString m_reportPath;       ///< The JSON report; empty: none.
    wxString m_planPath;         ///< The core's plan JSON; empty: none.
    wxString m_scenePath;        ///< The exact scene (fp::scene_json_text); empty: none.
    bool     m_overwriteInput;   ///< The output may be the input board.
    bool     m_saveField;        ///< Keep the field (shapes and copper) in the output board.
    bool     m_strict;           ///< Left-out nets or DRC errors make a nonzero exit.
    bool     m_noMoveParts;      ///< The planner leaves every part where it is (else the
                                 ///< field's own setting, on by default).
    wxString m_stack;            ///< "lanes-in2" or "power-plane"; empty: the field's own
                                 ///< setting (by default the board's: the power plane when an
                                 ///< inner layer holds a zone of a net other than ground).
    wxString m_powerNet;         ///< The power plane's rail; empty: the field's own setting.
    wxString m_planeNets;        ///< Rails pinned to a region of the power layer (comma
                                 ///< separated); empty: the field's own setting.
    wxString m_trackNets;        ///< Rails pinned to tracks, the same.
    wxString m_planeGrow;        ///< How far (mm) a region of the power layer grows into the
                                 ///< free layer, or "fill" (a negative number is the same);
                                 ///< empty: the field's own setting (3 mm by default).
    double   m_planeNeck;        ///< A region's least width where it necks, mm (0: the
                                 ///< field's own setting, 0.3 by default).
    double   m_planeMinWidth;    ///< The power layer's zones' least width, mm (0: the field's
                                 ///< own setting, 0.2 by default).
    double   m_planeBackgroundWidth; ///< The background's own corridors to its vias, mm (below
                                     ///< 0: the field's own setting, 1.0 by default).
    double   m_planeBridge;      ///< The least width a plane joins by, mm (below 0: the field's
                                 ///< own setting, 0.4 by default).
    double   m_planeSliver;      ///< Background narrower than this beside a region goes to the
                                 ///< region, mm (below 0: the field's own setting, 1.0).
    double   m_planeClose;       ///< A region's bays up to this radius are filled, mm (0: off;
                                 ///< below 0: the field's own setting, 4.0).
    double   m_planeAntipadGap;  ///< The router keeps two vias' antipads (or a via's and a
                                 ///< through-hole pad's) out of KiCad's neck band up to this
                                 ///< gap, mm (0: off; below 0: the field's own setting, off).
    bool     m_keepBackClear;    ///< Parts on the back kept clear of other copper on the back
                                 ///< layer and of vias (else the field's own setting, off by
                                 ///< default).
    bool     m_progress;         ///< The planner's stages to stderr as they pass
                                 ///< ("progress STAGE LANDED OF SECONDS").
    double   m_budget;           ///< The cold plan's wall-clock budget, seconds (0: none; the
                                 ///< field's own setting is not used here).
};

#endif
