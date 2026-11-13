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
class ZONE;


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

    /// The power-plane stack: hops share the front, lanes on the other outer layer, m_power a
    /// plane for one rail.  Else (lanes on an inner layer) m_power is UNDEFINED_LAYER.
    bool                  m_powerStack = false;
    bool                  m_stackByDefault = true;   ///< Not named in the settings.
    PCB_LAYER_ID          m_power = UNDEFINED_LAYER;
    wxString              m_powerNet;   ///< Named, or the net of a zone already on m_power;
                                        ///< empty: the planner takes the rail with most pads.
    wxString              m_stackWhy;   ///< The stack in words, and why it was taken.

    bool Ok() const { return m_problem.IsEmpty(); }
};


/**
 * The layer roles on aBoard: the settings' names where given (and valid), else the defaults.
 * The stack: the settings' (m_stack), else the power plane when an inner layer already holds a
 * copper zone of a net other than ground (that layer and net), else lanes on an inner layer.
 * Lanes on an inner layer: the front F.Cu, the ground plane the first inner layer holding a
 * ground zone (else any zone, else the first inner layer set as a power plane, else In1.Cu),
 * the lanes the next free inner signal layer, the hops B.Cu.  The power plane: the front and
 * the hops F.Cu, the lanes B.Cu, the ground as before, the power plane the inner layer of the
 * non-ground zone (else the first inner layer that is not the ground's).
 */
FIELD_LAYERS FieldLayers( const BOARD* aBoard, const FIELD_SETTINGS& aSettings );


/**
 * What the planner plans on: one chart, or a field.  A lone hub or a lone open stroke (no band,
 * no inner zone of its own) is planned as a chart, exactly as the first version planned it;
 * anything more (several shapes, round ends, a tail, a band) is a field, through
 * fp::Planner::set_field().
 */
struct FIELD_SHAPES
{
    bool          m_field = false;
    fp::ChartSpec m_chart;
    fp::FieldSpec m_spec;     ///< mm; ids are the shapes' ids.
};


struct FIELD_SCENE;

/**
 * What the planner plans on for aDef (lengths from its settings).  False (aWhy) when nothing
 * complete is drawn.  A band's nets are those named on its stroke (with aScene, its signal nets
 * among them: a ground or rail named is left off).  With aBoard, where each net ends is read from
 * its pads: its pin at the hub is its pad nearest the hub; the part the band ends on (its fan)
 * is, of the parts holding a riding net's other pads, those under the stroke's end or within
 * 5 mm of it, the one with the most of the band's nets; a peeled net leaves for its pad nearest
 * the band.  The nets go in their order across the end part's pads as the band arrives; its
 * stroke stops short of that part (room for the fan); and a hub with a banded tail and no inner
 * zone of its own gets one from the part most of the band's hub pins are on (its pads' reach, a
 * via and a clearance beyond).
 */
bool FieldShapes( const FIELD_DEF& aDef, FIELD_SHAPES& aOut, wxString* aWhy = nullptr,
                  const BOARD* aBoard = nullptr, const FIELD_SCENE* aScene = nullptr );


/**
 * An old save's parts converted, once (FIELD_DEF::HasOldParts()): snapped points moved to where
 * their parts are now, a band's nets named by the old rule (the signal nets the hub's part
 * shares with the part the tail ended on, and a peel's part's nets the hub's part shares), a
 * peel's part turned into its nets; then the parts are let go.  False when there was nothing to
 * convert (or no board).
 */
bool FieldMigrate( FIELD_DEF& aDef, const BOARD* aBoard );


/// The board as the planner sees it, and what was decided on the way.
struct FIELD_SCENE
{
    fp::Scene             m_scene;
    FIELD_LAYERS          m_layers;
    wxString              m_ground;          ///< The ground net, or empty.
    wxString              m_power;           ///< The power plane's net (the power stack), as
                                             ///< the planner will take it; else empty.
    std::vector<wxString> m_signals;
    std::vector<wxString> m_rails;
    std::vector<wxString> m_marked;
    std::vector<wxString> m_notes;           ///< In words: what the person should know.
    int                   m_backPads = 0;    ///< Surface pads on neither the front nor a B.Cu
                                             ///< field layer: obstacles only.
    int                   m_backTerminals = 0;   ///< Surface pads on B.Cu (a field layer):
                                                 ///< terminals there (fp::PadIn::back).
    int                   m_signalOf = 0;    ///< Connections the signal nets need.
    int                   m_railOf = 0;      ///< Connections the rails need.
    std::string           m_key;             ///< A digest of all but the shapes: equal keys
                                             ///< plan with the same fp::Planner.
    FIELD_SHAPES          m_shapes;          ///< The shapes as they were when it was built.
    wxString              m_why;             ///< Why there is no scene (FieldBuildScene false).

    /// The nets whose hub pins take no place on a hub's ring of dots (the ground: it has its
    /// plane), as the planner skips them.
    std::vector<std::string> SkipNets() const
    {
        std::vector<std::string> out;

        for( const wxString& n : { m_ground, m_power } )
        {
            if( !n.IsEmpty() )
                out.push_back( std::string( n.ToUTF8() ) );
        }

        return out;
    }
};


/**
 * The self-check on a plan about to be committed: fp::copper_joins() finds, net by net, the
 * joins between its pads that its copper really makes (by geometry alone).  A signal net that
 * claims more than that is not counted for the difference: aPlan's done goes down,
 * copper_unjoined up, and the net is listed left out ("its copper does not join").  The core
 * runs the same check inside every plan, so this finds something only when the plan changed
 * on the way.  Returns the connections taken off.
 */
int FieldSelfCheck( fp::Plan& aPlan, const FIELD_SCENE& aScene );


/**
 * Build the scene for aDef on aBoard: the outline (Edge.Cuts lines and arcs), every pad with
 * its exact shape and net, holes, rule areas as keepouts, existing copper as obstacles (but
 * aIgnore's, the field's own), the rules from the net classes and the board's constraints,
 * the layer roles, the nets in planning order (signals by name, rails, ground) and the marked
 * nets.  The shapes are aDef's (FieldShapes()).  False (aOut.m_why) when there is nothing to
 * plan.
 */
bool FieldBuildScene( const BOARD* aBoard, const FIELD_DEF& aDef, const std::set<KIID>& aIgnore,
                      FIELD_SCENE& aOut );

/// The chart of aDef's first complete shape, in mm.  False (aWhy) when it has none.
bool FieldChart( const FIELD_DEF& aDef, fp::ChartSpec& aOut, wxString* aWhy = nullptr );


/**
 * The plan as board items: tracks (PCB_TRACK, PCB_ARC where it curves) and through vias, on
 * aScene's layers, with aBoard's nets, parented to aBoard but not added to it.
 */
std::vector<BOARD_ITEM*> FieldMakeCopper( const fp::Plan& aPlan, const FIELD_SCENE& aScene,
                                          BOARD* aBoard );


/**
 * The planes the plan counts on (fp::Plan::planes: the ground, and the power plane on the power
 * stack) that aBoard has no copper zone for, on that layer for that net: a zone each over the
 * board's outline (its Edge.Cuts box), as the playground boards' ground zone is made (pads
 * joined solid, 0.5 mm edge hatch, the board's own clearances), unfilled, parented to aBoard but
 * not added to it.  A plane already poured is used as it is.  The power layer's background,
 * which the planner self-checked (PlaneOut::pieces), is made as it was checked: least width
 * PlaneOut::min_width, clearance aClearance mm (the scene's; 0: the board's), pads solid.
 */
std::vector<ZONE*> FieldPlaneZones( const fp::Plan& aPlan, const BOARD* aBoard,
                                    double aClearance = 0.0 );


/**
 * The power layer's regions (fp::Plan::planes with an outline: the power planning phase): a
 * zone per outline on the plane's layer for its rail, at the plan's priority (distinct per
 * region, the smaller higher) shifted above every zone of the layer's background net that is
 * not aOwn's, filled as the planner's self-check filled it: least width PlaneOut::min_width,
 * clearance aClearance mm (the scene's rule; 0: the board's), pads and vias joined solid.
 * Unfilled, parented to aBoard but not added to it.  They are the field's own (a Route Field
 * run replaces them).  A rail already poured on that layer by a zone not aOwn's is used as it is.
 */
std::vector<ZONE*> FieldRegionZones( const fp::Plan& aPlan, const BOARD* aBoard,
                                     const std::set<KIID>& aOwn = {}, double aClearance = 0.0 );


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
    /// Every plane (fp::Plan::planes): the ground, and the power plane on the power stack.
    struct PLANE
    {
        wxString m_net;
        wxString m_layer;
        int      m_pads = 0;       ///< Its pads ...
        int      m_unjoined = 0;   ///< ... and how many reach it in no copper.
        bool     m_power = false;  ///< The power plane (else the ground).
        bool     m_region = false; ///< A region of the power layer (the power planning phase),
                                   ///< not the whole layer: one zone per outline, above the
                                   ///< background (m_priority).
        int      m_priority = 0;
        double   m_width = 0.0;    ///< A region's least width (its rail's), mm.
        double   m_area = 0.0;     ///< A region's area, mm^2 (its outlines).
        int      m_outlines = 0;   ///< A region's outlines (one zone each).
        int      m_holes = 0;      ///< Holes in a region's outlines (each a hole in its zone),
                                   ///< or the background's plugs (holes in the whole-layer zone).
        /// The self-check's necks in its pour: copper narrower than the board's minimum
        /// connection width (the zone's least width when the board gives none) joining two wider
        /// parts (where, mm; how wide, mm), as KiCad's DRC warns.
        std::vector<std::pair<VECTOR2D, double>> m_necks;
        /// Its thin places: necks from the board's minimum connection width up to the zone's
        /// least width (where, mm; how wide, mm).  KiCad's DRC passes them: a note, not a problem.
        std::vector<std::pair<VECTOR2D, double>> m_thin;
        int      m_pieces = 0;     ///< The power layer's planes: the joined groups of its pads
                                   ///< once poured as KiCad fills (the core's self-check; 1: all
                                   ///< joined, so KiCad's unconnected items on it are pieces - 1;
                                   ///< 0: not checked).
        double   m_minWidth = 0.0; ///< The zone least width the self-check filled with, mm.
        wxString m_note;           ///< The core's word on it (a region in pieces).
        std::vector<std::vector<VECTOR2D>> m_outline;   ///< A region's outlines, IU.
    };

    std::vector<PLANE> m_planes;

    /// A rail the planning phase wanted on the power layer but routed as tracks, and why.
    struct TRACKED
    {
        wxString m_net;
        wxString m_why;
    };

    std::vector<TRACKED> m_railsAsTracks;
    wxString             m_wideRails;      ///< The other stack: the wide rails that want a
                                           ///< power layer, in the core's words (else empty).
    double            m_planeCutPct = 0.0; ///< Share of the ground plane the antipads cut.
    double            m_planeSlotMm = 0.0; ///< The longest slot of merged antipads.
    BOX2I             m_planeSlot;         ///< Where it is.
    wxString          m_planeLayer;
    int               m_joins = 0;         ///< Hop-to-lane and stub-to-dot joins at a via ...
    int               m_joinsRounded = 0;  ///< ... and how many got a fillet.
    int               m_copperUnjoined = 0;   ///< Joins planned that the self-check did not
                                              ///< find in the copper (not counted).
    bool              m_warm = false;      ///< A warm plan (while dragging): the release plan
                                           ///< is the one that counts.
    std::vector<LEFT> m_leftOut;           ///< Nets left out, and why.

    /// A part the plan moves (fp::Plan::moves): in words, and where it was and goes.
    struct MOVED
    {
        wxString m_ref;
        wxString m_words;      ///< "R1 moved 0.5 mm down: lands MCU_USB_DM"
        BOX2I    m_from;       ///< Its courtyard (else its pads) where it was ...
        BOX2I    m_to;         ///< ... and where the plan has it.
    };

    std::vector<MOVED> m_moves;
    std::vector<LEFT> m_stuckPads;         ///< Pads that cannot get out.

    /// What a person drawing the field should know: the core's problems (saddles, lanes cut,
    /// dead ends, pads in an inner zone or on a seam, band notes) and the bands' order
    /// crossings with the nets named.
    struct PROBLEM
    {
        wxString m_kind;
        wxString m_what;
        int      m_count = 0;
        BOX2I    m_box;        ///< Where to look (empty: nowhere in particular).
    };

    std::vector<PROBLEM> m_problems;

    /// A rail laid narrower where its width did not fit (fp::Plan::necks): its net, its width,
    /// the neck's width and the neck's length (mm).
    struct NECK
    {
        wxString m_net;
        double   m_width = 0.0;
        double   m_neck = 0.0;
        double   m_length = 0.0;
    };

    std::vector<NECK>     m_necks;
    std::vector<wxString> m_skipped;   ///< Stages not run (the budget ran out, or too large a
                                       ///< board for them): fp::Plan::skipped.
    std::vector<std::pair<wxString, double>> m_rails;   ///< Each rail and its width (mm).

    /// Each band in a line: its lanes and nets, the peel, the radii, the crossings; then the
    /// pin swaps that would remove the crossings (words only: nothing is swapped).
    std::vector<wxString> m_bands;
};

/**
 * aScene with aMoves (a plan's moved parts) applied: their pads and courtyards moved by
 * (dx, dy) and turned by rotate about the footprint's origin, so a plan made for the moved board
 * is checked, measured and made into copper against that board.
 */
FIELD_SCENE FieldMovedScene( const FIELD_SCENE& aScene, const std::vector<fp::Move>& aMoves );

/// A plan's move in words: "R1 moved 0.5 mm down: lands MCU_USB_DM".
wxString FieldMoveWords( const fp::Move& aMove );


FIELD_METERS FieldMeters( const fp::Plan& aPlan, const FIELD_SCENE& aScene, const BOARD* aBoard,
                          const FIELD_SHAPES* aShapes = nullptr );


/// A band's order crossings, with the nets named.
struct FIELD_CROSSING
{
    std::string m_band;
    bool        m_atHub = true;   ///< Else at the fan.
    std::string m_netA;
    std::string m_netB;           ///< Empty: m_netA is on the wrong side of the stroke.
    fp::V       m_at;             ///< mm
};

/**
 * The band crossings, net by net: round the hub the core's own (a band net's spoke passing
 * under another band net's ring: m_netA over, m_netB under, as the core names them), from
 * aPlanned (a plan's bands) or else as the bands would be built now; at the fan the pairs whose
 * pads' order across the band goes against the band's (peeled nets left out).  aSpec as planned
 * (the pads' board); aSkipNets: nets whose hub pins take no place on the ring (ground).
 */
std::vector<FIELD_CROSSING> FieldBandCrossings( const fp::FieldSpec& aSpec,
                                                const std::vector<fp::PadIn>& aPads,
                                                const fp::Rules& aRules,
                                                const std::vector<fp::BandReport>* aPlanned = nullptr,
                                                const std::vector<std::string>& aSkipNets = {} );

/// The pinned lanes of aSpec's bands (one exact path per net), as the planner will route them.
std::vector<fp::PinnedLane> FieldBandLanes( const fp::FieldSpec& aSpec,
                                            const std::vector<fp::PadIn>& aPads,
                                            const fp::Rules& aRules,
                                            std::vector<fp::BandReport>* aReports = nullptr,
                                            const std::vector<std::string>& aSkipNets = {} );

/// A plan is worse than what was built: more connections missing, or more left out.
bool FieldPlanWorse( const FIELD_METERS& aNew, int aOldConnections, int aOldNeeded,
                     int aOldLeftOut );


/// A path of the core's (mm) as a polyline in IU, arcs cut finely.
std::vector<VECTOR2D> FieldPathPoints( const fp::Path& aPath );


/// The field as the overlay draws it: some of its lanes and hops, and the drawn curves.
struct FIELD_FAMILIES
{
    struct BAND_LANE
    {
        wxString              m_net;
        std::vector<VECTOR2D> m_pts;     ///< IU
    };

    std::vector<std::vector<VECTOR2D>> m_lanes;   ///< IU, inside the board's box.
    std::vector<std::vector<VECTOR2D>> m_hops;
    std::vector<VECTOR2D>              m_shape;   ///< A lone stroke as the chart has it (IU).
    std::vector<std::vector<VECTOR2D>> m_curves;  ///< Every stroke as the field has it (IU).
    std::vector<BAND_LANE>             m_bandLanes;   ///< Bands: their nets' pinned lanes.
    std::vector<VECTOR2I>              m_saddles;     ///< Where two shapes' lanes meet.
    std::vector<fp::BandReport>        m_bands;
    double                             m_step = 0.0;   ///< mm between the lines drawn.
    wxString                           m_why;          ///< The field cannot be drawn: why.
};

/**
 * Lanes and hops of aChart over aBoard's box, every k-th of the pitch so that at most about
 * aMaxLines of each are drawn.  Cheap (no planning): the overlay follows a drag with it.
 */
FIELD_FAMILIES FieldFamilies( const fp::ChartSpec& aChart, const BOX2I& aBoard, double aPitchMm,
                              int aMaxLines = 48 );

/**
 * The same for a chart or a field.  A field's are drawn from the grid contract
 * (fp::FieldGrid: lanes(v), hop_ray, hop_end, saddles); its bands' pinned lanes from aPads
 * (none without them).  A few tens of milliseconds: the overlay follows a drag and the blend
 * dial with it.
 */
FIELD_FAMILIES FieldFamilies( const FIELD_SHAPES& aShapes, const BOX2I& aBoard,
                              const fp::Rules& aRules, const std::vector<fp::PadIn>* aPads,
                              int aMaxLines = 48,
                              const std::vector<std::string>& aSkipNets = {} );

#endif // FIELD_SCENE_H
