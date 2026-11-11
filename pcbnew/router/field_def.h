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
 * settings.  A stroke that leaves a hub is that hub's tail; a tail that ends on a part may be a
 * band (its lanes a tight bundle, one net each, gathered from the hub's rings and fanned into
 * the part).  Saved as JSON in the board file (PCB_ROUTE_FIELD); a field saved by the first
 * version (one shape) loads as a field of that one shape.
 *
 * Points are board coordinates (IU).  A point may be snapped to a footprint: it is then kept as
 * an offset in the footprint's own frame and follows the footprint when it moves or turns.
 */
struct FIELD_SNAP
{
    KIID     m_footprint;
    wxString m_reference;   ///< To find it again when the UUID is gone.
    VECTOR2I m_offset;      ///< In the footprint's frame (unrotated), IU.

    bool operator==( const FIELD_SNAP& aOther ) const = default;
};


/**
 * A peel: a band's nets that also end on a part beside the band leave it on the way there (one
 * gentle bend off the band and straight in), instead of riding it to its end.  The part is kept
 * by UUID (and reference, to find it again).
 */
struct FIELD_PEEL
{
    KIID                  m_footprint;
    wxString              m_reference;
    std::vector<wxString> m_nets;            ///< Empty: every band net with a pad on the part.
    double                m_approach = 0.6;  ///< The straight into a pad, mm.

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
    std::map<int, FIELD_SNAP> m_snaps;   ///< Point index -> its footprint.

    wxString m_id;              ///< Unique in its field ("hub1", "stroke2"): gathers name it.

    // Strokes
    bool     m_roundStart = false;   ///< Its first end round (the lanes wrap it), else open
                                     ///< (the lanes run straight on past it).  A tail's is
                                     ///< always round (round its hub).
    bool     m_roundEnd = false;     ///< Its last end, the same.
    wxString m_from;            ///< A tail: the hub it leaves (its first point is that hub's).
    bool     m_band = false;    ///< A tail ending on a part: its lanes a tight band, one net each
                                ///< ("fit": the nets between the hub's part and that part).
    double   m_bend = -1.0;     ///< Corners rounded at this radius, mm; -1: the settings'.

    // Lengths, mm; -1 (or 0 where said) for the planner's choice
    double   m_inner = -1.0;    ///< Lanes nearer the shape than this are not used.
    double   m_bandPitch = 0.0; ///< A band's lanes centre to centre; 0: track + clearance.
    double   m_ringPitch = 0.0; ///< The gather's rings round the hub; 0: twice the band pitch.
    double   m_firstRing = -1.0;///< The innermost ring; -1: the hub's inner zone.
    double   m_peel = -1.0;     ///< The gather's least radius; -1: the blend, at least 1 mm.
    double   m_approach = 1.0;  ///< The fan's straight into a pad.
    double   m_fan = -1.0;      ///< A band ends this far before its part's first row of pads
                                ///< (room for the fan); -1: from the pads' spread.
    std::vector<FIELD_PEEL> m_peels;   ///< A band's peels to parts beside it.

    bool operator==( const FIELD_SHAPE& aOther ) const = default;

    /// Usable: a hub has a point, a stroke two.
    bool Complete() const
    {
        return m_kind == KIND::HUB ? m_points.size() >= 1 : m_points.size() >= 2;
    }

    bool IsHub() const { return m_kind == KIND::HUB; }
    bool IsTail() const { return m_kind == KIND::STROKE && !m_from.IsEmpty(); }

    /// A stroke's last end is on a part (a connector): the part's snap, or null.
    const FIELD_SNAP* EndSnap() const;

    /// A band can be had: a tail whose last end is on a part.
    bool CanBand() const { return IsTail() && EndSnap() != nullptr; }
};


/**
 * The settings of a field.  Lengths are millimetres; 0 means "from the rules" (the net
 * classes and the board's constraints), so a field that never touched them follows its rules.
 */
struct FIELD_SETTINGS
{
    // Layer roles, by name; empty: the default (FieldDefaultLayers())
    wxString m_front;
    wxString m_ground;
    wxString m_lane;
    wxString m_hop;

    double   m_pitch = 0.0;        ///< Lane pitch, centre to centre; 0: track + clearance.
    double   m_track = 0.0;        ///< Signal track width; 0: the Default net class's.
    double   m_clearance = 0.0;    ///< 0: the largest clearance of the nets routed.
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

    bool operator==( const FIELD_SETTINGS& aOther ) const = default;
};


struct FIELD_DEF
{
    static constexpr int VERSION = 2;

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
     * made free strokes, every tail's first point on its hub, bands only on tails ending on a
     * part.
     */
    void Tidy();

    /// Snapped points moved to where their footprints are on aBoard (tails follow their hubs).
    /// True when any moved.
    bool FollowSnaps( const BOARD* aBoard );

    /// Every point moved by aDelta (snapped points too: their offsets are kept).
    void Move( const VECTOR2I& aDelta );

    std::string ToJson() const;
    bool        FromJson( const std::string& aJson );
};


/// The footprint a snap names on aBoard (UUID, then reference), or null.
FOOTPRINT* FieldSnapFootprint( const BOARD* aBoard, const FIELD_SNAP& aSnap );

/// The part a peel names on aBoard (UUID, then reference), or null.
FOOTPRINT* FieldPeelFootprint( const BOARD* aBoard, const FIELD_PEEL& aPeel );

/// A snap of aPoint to aFootprint.
FIELD_SNAP FieldMakeSnap( const FOOTPRINT* aFootprint, const VECTOR2I& aPoint );

/// Where a snap is now.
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
 * tail finished on a part offers a band, and has one at once (ToggleBand() takes it away).
 */
class FIELD_EDITOR
{
public:
    explicit FIELD_EDITOR( FIELD_DEF& aDef ) : m_def( aDef ) {}

    /// How near a hub's handle a click must be to land on it (IU).
    void SetReach( int aReach ) { m_reach = aReach; }
    int  Reach() const { return m_reach; }

    /// Drop another hub at aPos; on a footprint (aOn) it snaps to the footprint's centre.
    /// Returns its index (it is selected).
    int DropHub( const VECTOR2I& aPos, const FOOTPRINT* aOn );

    /// The pen: a click.  The first starts another stroke: on a hub's handle a tail of that
    /// hub, on a footprint snapped to it.  aOn: the footprint under the click, or null.
    void PenClick( const VECTOR2I& aPos, const FOOTPRINT* aOn );

    /// Where the pen would put its next point (the rubber band), or nothing.
    void PenHover( const std::optional<VECTOR2I>& aPos ) { m_hover = aPos; }

    /**
     * End the stroke (double-click, Enter).  A last end on a hub's handle makes it that hub's
     * tail; else on a footprint (aLastOn) it snaps to it.  A tail ending on a part has a band.
     * False when the stroke had fewer than two points (it is dropped).
     */
    bool PenFinish( const FOOTPRINT* aLastOn = nullptr );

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
     * Move a point (a drag).  A snapped point dragged loses its snap unless dropped on a
     * footprint (aOn): then it snaps there.  A hub moved takes its tails' first points along.
     * A tail's first point dropped away from its hub leaves the hub (the stroke is free); a free
     * stroke's end dropped on a hub's handle becomes its tail.  aDrop: the drag ends here (a
     * move on the way snaps and attaches nothing).
     */
    void MovePoint( int aShape, int aIndex, const VECTOR2I& aPos, const FOOTPRINT* aOn,
                    bool aDrop = true );

    /// A whole shape moved by aDelta (its snaps let go; a hub's tails follow).
    void MoveShape( int aShape, const VECTOR2I& aDelta );

    /// Delete a point; a hub or a stroke left with one point goes entirely.
    void DeletePoint( int aShape, int aIndex );

    /// Delete a whole shape (a hub's tails become free strokes).
    void DeleteShape( int aShape );

    /// A stroke's ends round <-> open: aEnd 0 the first, 1 the last, -1 both (round when
    /// either is open).  False for a hub.
    bool ToggleRound( int aShape, int aEnd = -1 );

    /// A tail ending on a part: band <-> plain.  False when it cannot have one.
    bool ToggleBand( int aShape );

    /**
     * A band's peel to aPart on or off (J with the cursor on a part beside the selected band).
     * False when aShape is not a band, or aPart is the band's own end part or its hub's part.
     */
    bool TogglePeel( int aShape, const FOOTPRINT* aPart );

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
