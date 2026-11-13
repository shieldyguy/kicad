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

#ifndef FIELD_DEF_H
#define FIELD_DEF_H

#include <map>
#include <optional>
#include <string>
#include <vector>

#include <kiid.h>
#include <math/vector2d.h>
#include <wx/string.h>

class BOARD;
class FOOTPRINT;


/**
 * Route Field: what the person drew and set, apart from the board it is drawn on.
 *
 * A field is a list of shapes (hubs and strokes, any number, mixed), a blend (how much the
 * shapes melt into one another: the smooth minimum's width, mm), the layer roles, and the
 * settings.  A stroke that leaves a hub is that hub's tail; a tail may carry a band: its lanes a
 * tight bundle, one net each, gathered from the hub's rings.  Which nets ride the band is a list
 * of net names (the person's or an agent's); where each net's ends are is read from its pads.
 * Saved as JSON in the board file (PCB_ROUTE_FIELD); a field saved by the first version (one
 * shape) loads as a field of that one shape.
 *
 * Points are board coordinates (IU).  Shapes do not belong to parts: a point stays where it is
 * put when a part moves.
 */

/**
 * What a description saved before shapes stopped belonging to parts said about parts: a point
 * snapped to a footprint (kept as an offset in the footprint's frame).  Read from old saves only
 * and converted once (FieldMigrate(), field_scene.h); never written by a new save.
 */
struct FIELD_SNAP
{
    KIID     m_footprint;
    wxString m_reference;   ///< To find it again when the UUID is gone.
    VECTOR2I m_offset;      ///< In the footprint's frame (unrotated), IU.

    bool operator==( const FIELD_SNAP& aOther ) const = default;
};


/**
 * A peel: some of a band's nets leave it on the way (one gentle bend off the band and straight
 * into a pad) instead of riding it to its end.  The nets by name, a subset of the band's; the
 * place each leaves is found from its pads (the pad of that net nearest the band, not its hub
 * pin and not on the band's end part), as the planner places a peel.
 */
struct FIELD_PEEL
{
    std::vector<wxString> m_nets;
    double                m_approach = 0.6;  ///< The straight into a pad, mm.

    // An old save's peel named a part, not nets: converted once by FieldMigrate()
    KIID     m_oldFootprint = KIID( 0 );
    wxString m_oldReference;

    bool operator==( const FIELD_PEEL& aOther ) const = default;
};


struct FIELD_SHAPE
{
    enum class KIND
    {
        HUB,      ///< A point: lanes are circles round it, hops its spokes.
        STROKE    ///< Two or more points: lanes run beside it, hops square to it.
    };

    KIND                     m_kind = KIND::HUB;
    std::vector<VECTOR2I>    m_points;

    wxString m_id;              ///< Unique in its field ("hub1", "stroke2"): gathers name it.

    // Strokes
    bool     m_roundStart = false;   ///< Its first end round (the lanes wrap it), else open
                                     ///< (the lanes run straight on past it).  A tail's is
                                     ///< always round (round its hub).
    bool     m_roundEnd = false;     ///< Its last end, the same.
    wxString m_from;            ///< A tail: the hub it leaves (its first point is that hub's).
    std::vector<wxString> m_bandNets;   ///< A tail's band: its nets by name (empty: no band).
    double   m_bend = -1.0;     ///< Corners rounded at this radius, mm; -1: the settings'.

    // Lengths, mm; -1 (or 0 where said) for the planner's choice
    double   m_inner = -1.0;    ///< Lanes nearer the shape than this are not used.
    double   m_strength = 1.0;  ///< Its influence: a point belongs to the shape with the least
                                ///< distance / strength (a weaker hub beside a stronger one owns
                                ///< a well the stronger one's lanes wrap round).  Unitless.
    double   m_bandPitch = 0.0; ///< A band's lanes centre to centre; 0: track + clearance.
    double   m_ringPitch = 0.0; ///< The gather's rings round the hub; 0: twice the band pitch.
    double   m_firstRing = -1.0;///< The innermost ring; -1: the hub's inner zone.
    double   m_peel = -1.0;     ///< The gather's least radius; -1: the blend, at least 1 mm.
    double   m_approach = 1.0;  ///< The fan's straight into a pad.
    double   m_fan = -1.0;      ///< A band ends this far before its end part's first row of
                                ///< pads (room for the fan); -1: from the pads' spread.
    std::vector<FIELD_PEEL> m_peels;   ///< A band's nets that leave it on the way.

    // An old save's snaps (point index -> footprint) and its band flag (the band's nets were
    // then the nets between the hub's part and the part the tail ended on): converted once by
    // FieldMigrate(), never written by a new save
    std::map<int, FIELD_SNAP> m_oldSnaps;
    bool                      m_oldBand = false;

    bool operator==( const FIELD_SHAPE& aOther ) const = default;

    /// Usable: a hub has a point, a stroke two.
    bool Complete() const
    {
        return m_kind == KIND::HUB ? m_points.size() >= 1 : m_points.size() >= 2;
    }

    bool IsHub() const { return m_kind == KIND::HUB; }
    bool IsTail() const { return m_kind == KIND::STROKE && !m_from.IsEmpty(); }

    /// A band can be had: the planner gathers a band from its hub's rings, so only a tail.
    bool CanBand() const { return IsTail(); }

    /// It has a band: a tail with nets named for it.
    bool IsBand() const { return IsTail() && !m_bandNets.empty(); }

    /// The net is one of the band's.
    bool HasBandNet( const wxString& aNet ) const;

    /// The net is one of the band's peeled nets.
    bool IsPeeled( const wxString& aNet ) const;
};


/**
 * The settings of a field.  Lengths are millimetres; 0 means "from the rules" (the net
 * classes and the board's constraints), so a field that never touched them follows its rules.
 */
/// The layer stacks, as FIELD_SETTINGS::m_stack names them (and kicad-cli --stack).
#define FIELD_STACK_LANES wxS( "lanes-in2" )
#define FIELD_STACK_POWER wxS( "power-plane" )


struct FIELD_SETTINGS
{
    // Layer roles, by name; empty: the default (FieldDefaultLayers())
    wxString m_front;
    wxString m_ground;
    wxString m_lane;
    wxString m_hop;

    double   m_pitch = 0.0;        ///< Lane pitch, centre to centre; 0: track + clearance.
    double   m_track = 0.0;        ///< Signal track width; 0: the Default net class's.
    double   m_clearance = 0.0;    ///< 0: the Default class's (a class with a larger
                                   ///< clearance keeps its own, per net).
    double   m_via = 0.0;          ///< Via diameter; 0: the Default net class's.
    double   m_drill = 0.0;        ///< Via drill; 0: the Default net class's.
    double   m_minRadius = 0.5;    ///< The least radius copper turns on.
    double   m_hubRadius = 10.0;   ///< A hub's R0: the radius at which u is arclength.
    double   m_bendRadius = 0.0;   ///< A bent stroke: 0 smooth through its points, else
                                   ///< straight runs with corners rounded at this radius.
    wxString m_markedNets;         ///< Name patterns (wildcards), space or comma separated:
                                   ///< these nets stay on the front and are routed first.
    wxString m_markedClasses;      ///< Net class names, the same.
    std::map<wxString, double> m_railWidths;   ///< Per net: a rail at this width (mm).
    int      m_rounds = 4;         ///< Planning rounds (nets that failed go first next round).
    bool     m_moveParts = true;   ///< A net left out: the planner may move a small part
                                   ///< (3 or fewer surface pads, not locked) 0.5 to 2 mm.
    double   m_budget = 60.0;      ///< A cold plan's wall-clock budget, seconds: at the budget
                                   ///< the best plan so far, the stages not run listed (0: none).
                                   ///< kicad-cli takes its own (--budget; none by default).
    bool     m_keepBackClear = false;   ///< Parts on the back: no other net's copper on the
                                        ///< back layer, and no via, under their courtyards
                                        ///< (costly; off by default).

    /// The layer stack (FIELD_STACK_*): empty is the board's default (the power plane when an
    /// inner layer already holds a zone of a net other than ground, else lanes on In2);
    /// "lanes-in2": lanes on an inner layer, hops on the back, every rail routed as tracks;
    /// "power-plane": hops on the parts' layer, lanes on the back, the second inner layer a
    /// plane for one rail (its pads get vias to it).
    wxString m_stack;
    wxString m_powerNet;           ///< The power plane's rail; empty: the net of the zone
                                   ///< already on the plane's layer, else the rail with the
                                   ///< most pads.
    wxString m_planeNets;          ///< The power stack: rails pinned to a region of the power
                                   ///< layer (names, space or comma separated); empty: the
                                   ///< planner's rule (wide rails and rails with many pads).
    wxString m_trackNets;          ///< Rails pinned to tracks (never a region), the same.
    double   m_planeGrow = 3.0;    ///< The power stack: how far (mm) a region grows past its
                                   ///< corridors and vias into the free power layer; below 0
                                   ///< it fills all it can reach ("fill").
    double   m_planeNeck = 0.3;    ///< A region's least width where its corridors neck (mm).
    double   m_planeMinWidth = 0.2;   ///< The power layer's zones' least width (their min
                                      ///< thickness, mm): the planner's self-check fills with it.
    double   m_planeBackgroundWidth = 1.0; ///< The background's own corridors to every via of
                                           ///< its, kept free of regions (mm; or its rail's
                                           ///< width, if wider).
    double   m_planeBridge = 0.4;  ///< The least copper width a plane joins by where room is
                                   ///< short (mm): a margin over m_planeMinWidth.
    double   m_planeSliver = 1.0;  ///< Background narrower than this beside a region, or that
                                   ///< none of its vias reaches, goes to the region (mm).
    double   m_planeClose = 4.0;   ///< A region's concave bays up to this radius are filled:
                                   ///< compact pours (mm; 0: off).
    double   m_planeAntipadGap = 0.0; ///< The router keeps two vias' antipads (or a via's and
                                      ///< a through-hole pad's) out of KiCad's neck band, up to
                                      ///< this gap (mm; 0: off, the planner plugs the gap with a
                                      ///< hole instead; 0.22 turns it on).

    bool operator==( const FIELD_SETTINGS& aOther ) const = default;
};


struct FIELD_DEF
{
    static constexpr int VERSION = 3;

    std::vector<FIELD_SHAPE> m_shapes;
    double                   m_blend = 0.0;   ///< How much shapes blend: the smooth minimum's
                                              ///< width, mm (0: crisp seams).
    FIELD_SETTINGS           m_settings;

    bool operator==( const FIELD_DEF& aOther ) const = default;

    /// The first complete shape (where the field's words are drawn), or null.
    const FIELD_SHAPE* Planned() const;

    /// The complete shapes there are.
    int Complete() const;

    /// The shape with id aId, or -1.
    int Find( const wxString& aId ) const;

    /// An id no shape has yet ("hub3", "stroke1").
    wxString NewId( FIELD_SHAPE::KIND aKind ) const;

    /**
     * The shapes made consistent: ids given where missing or repeated, tails whose hub is gone
     * made free strokes, every tail's first point on its hub, bands only on tails (a band's nets
     * named once each), a peel's nets only the band's, empty peels gone.
     */
    void Tidy();

    /// An old save's parts (snaps, a band flag, peels by part) not yet converted
    /// (FieldMigrate()).
    bool HasOldParts() const;

    /// Every point moved by aDelta.
    void Move( const VECTOR2I& aDelta );

    std::string ToJson() const;
    bool        FromJson( const std::string& aJson );
};


/// The footprint an old save's snap names on aBoard (UUID, then reference), or null.
FOOTPRINT* FieldSnapFootprint( const BOARD* aBoard, const FIELD_SNAP& aSnap );

/// Where an old save's snap is now.
VECTOR2I FieldSnapPoint( const FOOTPRINT* aFootprint, const FIELD_SNAP& aSnap );

/// The footprint under aPos (in its courtyard, else its box; the smallest of several), or null.
FOOTPRINT* FieldFootprintAt( const BOARD* aBoard, const VECTOR2I& aPos );


/**
 * The gestures of the Route Field tool on a field's shapes, apart from the canvas (so they are
 * tested headless).  A field holds any number of shapes: each hub dropped and each stroke drawn
 * is another one.  One shape at a time is selected (the pane's shape settings are its).
 *
 * A stroke started on a hub's handle is that hub's tail (its first point stays on the hub); a
 * stroke whose last end is dropped on a hub's handle becomes that hub's tail (turned round).  A
 * tail has a band when nets are named for it (SetBand(), ToggleBandNet()).
 */
class FIELD_EDITOR
{
public:
    explicit FIELD_EDITOR( FIELD_DEF& aDef ) : m_def( aDef ) {}

    /// How near a hub's handle a click must be to land on it (IU).
    void SetReach( int aReach ) { m_reach = aReach; }
    int  Reach() const { return m_reach; }

    /// Drop another hub at aPos.  Returns its index (it is selected).
    int DropHub( const VECTOR2I& aPos );

    /// The pen: a click.  The first starts another stroke: on a hub's handle a tail of that hub.
    void PenClick( const VECTOR2I& aPos );

    /// Where the pen would put its next point (the rubber band), or nothing.
    void PenHover( const std::optional<VECTOR2I>& aPos ) { m_hover = aPos; }

    /**
     * End the stroke (double-click, Enter).  A last end on a hub's handle makes it that hub's
     * tail.  False when the stroke had fewer than two points (it is dropped).
     */
    bool PenFinish();

    /// The stroke being drawn loses its last point (its first stays).
    void PenBack();

    /// The stroke being drawn is dropped.
    void PenCancel();

    bool Drawing() const { return m_drawing >= 0; }

    /// The stroke being drawn, or -1.
    int DrawingShape() const { return m_drawing; }

    /// The handle nearest aPos within aReach: shape and point index.  A tail's first point is
    /// its hub's handle (the hub is found).
    std::optional<std::pair<int, int>> HitHandle( const VECTOR2I& aPos, int aReach ) const;

    /// The shape under aPos: a handle, else a stroke's drawn line within aReach; or -1.
    int HitShape( const VECTOR2I& aPos, int aReach ) const;

    /// The hub whose handle is within the reach of aPos, or -1.
    int HubAt( const VECTOR2I& aPos ) const;

    /**
     * Move a point (a drag).  A hub moved takes its tails' first points along.  A tail's first
     * point dropped away from its hub leaves the hub (the stroke is free); a free stroke's end
     * dropped on a hub's handle becomes its tail.  aDrop: the drag ends here (a move on the way
     * attaches nothing).
     */
    void MovePoint( int aShape, int aIndex, const VECTOR2I& aPos, bool aDrop = true );

    /// A whole shape moved by aDelta (a hub's tails follow).
    void MoveShape( int aShape, const VECTOR2I& aDelta );

    /// Delete a point; a hub or a stroke left with one point goes entirely.
    void DeletePoint( int aShape, int aIndex );

    /// Delete a whole shape (a hub's tails become free strokes).
    void DeleteShape( int aShape );

    /// A stroke's ends round <-> open: aEnd 0 the first, 1 the last, -1 both (round when
    /// either is open).  False for a hub.
    bool ToggleRound( int aShape, int aEnd = -1 );

    /**
     * A tail's band: its nets are aNets (in that order, each once), replacing any it had; peeled
     * nets no longer on the band stop peeling.  Empty aNets: no band.  False when aShape cannot
     * have a band (not a tail).
     */
    bool SetBand( int aShape, const std::vector<wxString>& aNets );

    /**
     * A net onto a tail's band or off it (J on a pad of that net): on when it was not, off
     * when it was (a band left with no nets is no band).  False when aShape cannot have a band
     * or aNet is empty.
     */
    bool ToggleBandNet( int aShape, const wxString& aNet );

    /**
     * A band's net leaves the band on the way (a peel) or rides it to the end again (Shift+J on
     * a pad of that net).  False when aShape is not a band or aNet is not one of its nets.
     */
    bool TogglePeelNet( int aShape, const wxString& aNet );

    /// Delete everything drawn.
    void Clear();

    int  Selected() const { return m_selected; }
    void Select( int aShape ) { m_selected = aShape; }

    const std::optional<VECTOR2I>& Hover() const { return m_hover; }

private:
    void erase( int aShape );

    FIELD_DEF&              m_def;
    int                     m_drawing = -1;
    int                     m_selected = -1;
    int                     m_reach = 500000;   ///< 0.5 mm
    std::optional<VECTOR2I> m_hover;
};

#endif // FIELD_DEF_H
