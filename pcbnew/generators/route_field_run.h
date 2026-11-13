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

#ifndef ROUTE_FIELD_RUN_H
#define ROUTE_FIELD_RUN_H

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>
#include <wx/string.h>

class BOARD;
class BOARD_COMMIT;
class BOARD_ITEM;
class FOOTPRINT;
class PCB_ROUTE_FIELD;
struct FIELD_DEF;
struct FIELD_METERS;
struct FIELD_RESULT;
struct FIELD_SCENE;

namespace fp
{
class Planner;
struct Move;
}


/**
 * Route Field without its window: what the tool's Route does (the scene, a cold plan, the
 * self-check, the copper into a PCB_ROUTE_FIELD on the board) and what its pane and KiCad's DRC
 * say about it, as JSON.  Shared by FieldDrive (qa) and `kicad-cli pcb route-field`.
 */


/**
 * A field description from a field file: the JSON FIELD_DEF saves (version 3), its points in
 * millimetres; with "units": "nm" the points are board units (nanometres), as the board file
 * keeps them.  False and aWhy when it does not read.
 */
bool FieldDefFromFile( const std::string& aText, FIELD_DEF& aDef, wxString& aWhy );

/// aDef as a field file: FIELD_DEF's JSON with its points in millimetres.
nlohmann::json FieldDefToFile( const FIELD_DEF& aDef );


/**
 * What a committed plan is, as the pane says it (lengths mm): layers, rules, nets, connections
 * of needed per class, ground pads, room, tracks and vias, left-out nets with their reason and
 * where, the plane, joins, timing, the problems (the first aMaxProblems; 0: all), their kinds
 * counted, the bands.
 */
nlohmann::json FieldRouteJson( const FIELD_SCENE& aScene, const FIELD_RESULT& aResult,
                               const FIELD_METERS& aMeters, int aMaxProblems = 80 );


/**
 * What --strict finds wrong in the report's planes (FieldRouteJson's "planes", or the summary's):
 * a plane with necks (under the board's minimum connection width: KiCad's DRC warns), one
 * reason each.  Thin places (from that minimum up to the zone's least width) KiCad passes: they
 * are a note, never a failure.
 */
std::vector<std::string> FieldStrictPlanes( const nlohmann::json& aPlanes );


/**
 * A plan's moved parts (fp::Plan::moves) applied to aBoard: each footprint of that reference
 * moved by (dx, dy) mm and turned by rotate degrees about its origin.  With aCommit each is
 * modified in it (so one undo puts the parts back with the copper).  The footprints moved; a
 * reference not on the board is skipped.
 */
std::vector<FOOTPRINT*> FieldApplyMoves( BOARD* aBoard, const std::vector<fp::Move>& aMoves,
                                         BOARD_COMMIT* aCommit = nullptr );


/// aField's copper replaced by aNew (added to aBoard and to the field); connectivity rebuilt.
void FieldReplaceCopper( BOARD* aBoard, PCB_ROUTE_FIELD* aField,
                         const std::vector<BOARD_ITEM*>& aNew );


struct FIELD_ROUTE_OPTIONS
{
    bool m_trace = true;        ///< Leave the plan in the live trace (field_worker.cpp).
    bool m_planJson = false;    ///< Keep the core's plan JSON (FIELD_ROUTED::m_planJson).
    bool m_sceneJson = false;   ///< Keep the exact scene (fp::scene_json_text).
    int  m_maxProblems = 80;    ///< 0: every problem.

    /// Called from inside the plan at each stage: the stage, the connections landed so far and
    /// of how many (fp::Planner::set_progress); empty: none.
    std::function<void( const std::string&, int, int )> m_progress;
};


struct FIELD_ROUTED
{
    bool             m_ok = false;
    std::string      m_why;            ///< Not routed: why.
    nlohmann::json   m_report;         ///< FieldRouteJson() and self_check_unjoined, items.
    std::string      m_planJson;
    std::string      m_sceneJson;
    PCB_ROUTE_FIELD* m_field = nullptr;   ///< The field routed (made when there was none).
};


/**
 * Route aDef on aBoard as the tool's Route does: the scene (aField's own copper left out), a
 * cold plan (aPlanner kept and reused for the same board), the self-check, the parts the plan
 * moved moved on the board (FieldApplyMoves; the report's "moves"), the copper made and
 * put into aField (made, named "Field" and added to aBoard when null), its description and
 * numbers taken.  Not routed (m_ok false, m_why): the board does not fit a field, nothing to
 * plan, or the planner stopped; then the board is untouched.
 */
FIELD_ROUTED FieldRoute( BOARD* aBoard, const FIELD_DEF& aDef, PCB_ROUTE_FIELD* aField,
                         std::unique_ptr<fp::Planner>& aPlanner, std::string& aPlannerKey,
                         const FIELD_ROUTE_OPTIONS& aOptions = FIELD_ROUTE_OPTIONS() );


/// Every zone of aBoard filled again (no commit, no teardrops), connectivity rebuilt.  The
/// copper zones there are (rule areas not counted).
int FieldRefillZones( BOARD* aBoard );


/**
 * KiCad's DRC on aBoard as it is (zones not refilled here), through the board's DRC engine:
 * errors by kind, warnings, the errors touching aField's copper, unconnected items per class of
 * their net as the field took it (signal, rail, ground, other) and the nets, and with a field
 * the connections made per class as KiCad counts them (signal_connected of signal_of,
 * rail_connected of rail_of), and the unconnected items per net (unconnected_by_net).
 */
nlohmann::json FieldDrcJson( BOARD* aBoard, const FIELD_DEF& aDef, const PCB_ROUTE_FIELD* aField );


/**
 * The power layer's planes against KiCad's fill: for each plane of aRoute["planes"] the core
 * self-checked (it has "pieces"), KiCad's unconnected items on its net (aDrc's
 * unconnected_by_net, after the zones were filled) as "kicad_unconnected", and "plane_match":
 * the plan's pieces - 1 equals KiCad's count.  A mismatch is added to aRoute["problems"] (kind
 * "plane match").  Returns one entry per checked plane (net, pieces, kicad_unconnected, match).
 */
nlohmann::json FieldPlaneMatch( nlohmann::json& aRoute, const nlohmann::json& aDrc );

#endif // ROUTE_FIELD_RUN_H
