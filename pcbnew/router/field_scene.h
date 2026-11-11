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

#ifndef FIELD_SCENE_H
#define FIELD_SCENE_H

#include <set>
#include <string>
#include <vector>

#include <field_core/field.h>

#include <kiid.h>
#include <layer_ids.h>
#include <math/box2.h>
#include <math/vector2d.h>
#include <wx/string.h>

#include "field_def.h"

class BOARD;
class BOARD_ITEM;


/// The four layer roles of a field, in the core's order (fp::Scene::layer_names).
enum FIELD_ROLE
{
    FIELD_FRONT = 0,    ///< Parts and short stubs.
    FIELD_LANE = 1,     ///< Lanes: curves at constant distance from the shape.
    FIELD_HOP = 2,      ///< Hops: lines square to the lanes.
    FIELD_GROUND = 3,   ///< The ground plane.
    FIELD_ROLES = 4
};


/// The board layers a field uses, and what was taken by default.
struct FIELD_LAYERS
{
    PCB_LAYER_ID          m_layer[FIELD_ROLES] = { UNDEFINED_LAYER, UNDEFINED_LAYER,
                                                   UNDEFINED_LAYER, UNDEFINED_LAYER };
    wxString              m_problem;   ///< Why the board cannot hold a field; empty when it can.
    std::vector<wxString> m_notes;     ///< Defaults taken, in words.

    bool Ok() const { return m_problem.IsEmpty(); }
};


/**
 * The layer roles on aBoard: the settings' names where given (and valid), else the defaults:
 * the front F.Cu, the ground plane the first inner layer holding a copper zone (else the first
 * inner layer set as a power plane, else In1.Cu), the lanes the next free inner signal layer,
 * the hops B.Cu.
 */
FIELD_LAYERS FieldLayers( const BOARD* aBoard, const FIELD_SETTINGS& aSettings );


/// The board as the planner sees it, and what was decided on the way.
struct FIELD_SCENE
{
    fp::Scene             m_scene;
    FIELD_LAYERS          m_layers;
    wxString              m_ground;          ///< The ground net, or empty.
    std::vector<wxString> m_signals;
    std::vector<wxString> m_rails;
    std::vector<wxString> m_marked;
    std::vector<wxString> m_notes;           ///< In words: what the person should know.
    int                   m_backPads = 0;    ///< Surface pads not on the front: obstacles only.
    int                   m_signalOf = 0;    ///< Connections the signal nets need.
    int                   m_railOf = 0;      ///< Connections the rails need.
    std::string           m_key;             ///< A digest of all but the chart: equal keys
                                             ///< plan with the same fp::Planner.
    wxString              m_why;             ///< Why there is no scene (FieldBuildScene false).
};


/**
 * Build the scene for aDef on aBoard: the outline (Edge.Cuts lines and arcs), every pad with
 * its exact shape and net, holes, rule areas as keepouts, existing copper as obstacles (but
 * aIgnore's, the field's own), the rules from the net classes and the board's constraints,
 * the layer roles, the nets in planning order (signals by name, rails, ground) and the marked
 * nets.  The chart is aDef's planned shape.  False (aOut.m_why) when there is nothing to plan.
 */
bool FieldBuildScene( const BOARD* aBoard, const FIELD_DEF& aDef, const std::set<KIID>& aIgnore,
                      FIELD_SCENE& aOut );

/// The chart for aDef's planned shape, in mm.  False (aWhy) when it has none.
bool FieldChart( const FIELD_DEF& aDef, fp::ChartSpec& aOut, wxString* aWhy = nullptr );


/**
 * The plan as board items: tracks (PCB_TRACK, PCB_ARC where it curves) and through vias, on
 * aScene's layers, with aBoard's nets, parented to aBoard but not added to it.
 */
std::vector<BOARD_ITEM*> FieldMakeCopper( const fp::Plan& aPlan, const FIELD_SCENE& aScene,
                                          BOARD* aBoard );


/// What the Field pane's meters say about a plan.
struct FIELD_METERS
{
    struct LEFT
    {
        wxString m_net;
        wxString m_reason;
        wxString m_ref;        ///< A pad's, when one pad is the trouble.
        wxString m_pad;
        int      m_missing = 0;
        BOX2I    m_box;        ///< Where to look: the pad, or the net's pads.
    };

    int               m_connections = 0;   ///< Made (the planner's front joins + attachments).
    int               m_needed = 0;        ///< Signal and rail connections there are.
    int               m_signalOf = 0;
    int               m_railOf = 0;
    int               m_lanesUsed = 0;     ///< Lanes used at the busiest cut ...
    int               m_lanesRoom = 0;     ///< ... against the lanes there is room for there.
    int               m_hopsUsed = 0;
    int               m_hopsRoom = 0;
    int               m_tracks = 0;
    int               m_vias = 0;
    double            m_seconds = 0.0;
    std::vector<LEFT> m_leftOut;           ///< Nets left out, and why.
    std::vector<LEFT> m_stuckPads;         ///< Pads that cannot get out.
};

FIELD_METERS FieldMeters( const fp::Plan& aPlan, const FIELD_SCENE& aScene, const BOARD* aBoard );

/// A plan is worse than what was built: more connections missing, or more left out.
bool FieldPlanWorse( const FIELD_METERS& aNew, int aOldConnections, int aOldNeeded,
                     int aOldLeftOut );


/// A path of the core's (mm) as a polyline in IU, arcs cut finely.
std::vector<VECTOR2D> FieldPathPoints( const fp::Path& aPath );


/// The field as the overlay draws it: some of its lanes and hops, and the drawn curve.
struct FIELD_FAMILIES
{
    std::vector<std::vector<VECTOR2D>> m_lanes;   ///< IU, inside the board's box.
    std::vector<std::vector<VECTOR2D>> m_hops;
    std::vector<VECTOR2D>              m_shape;   ///< The stroke as the chart has it (IU).
    double                             m_step = 0.0;   ///< mm between the lines drawn.
};

/**
 * Lanes and hops of aChart over aBoard's box, every k-th of the pitch so that at most about
 * aMaxLines of each are drawn.  Cheap (no planning): the overlay follows a drag with it.
 */
FIELD_FAMILIES FieldFamilies( const fp::ChartSpec& aChart, const BOX2I& aBoard, double aPitchMm,
                              int aMaxLines = 48 );

#endif // FIELD_SCENE_H
