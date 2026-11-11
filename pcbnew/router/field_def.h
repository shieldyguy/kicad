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
 * A field is a list of shapes (this first version plans with the first one: a hub, a straight
 * stroke or a bent stroke), a blend number (kept for later: how much shapes blend together),
 * the layer roles, and the settings.  Saved as JSON in the board file (PCB_ROUTE_FIELD), so a
 * list of shapes and a blend fit without a format change.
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

    bool operator==( const FIELD_SHAPE& aOther ) const = default;

    /// Usable: a hub has a point, a stroke two.
    bool Complete() const
    {
        return m_kind == KIND::HUB ? m_points.size() >= 1 : m_points.size() >= 2;
    }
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
    static constexpr int VERSION = 1;

    std::vector<FIELD_SHAPE> m_shapes;
    double                   m_blend = 0.0;   ///< Reserved: how much shapes blend (later).
    FIELD_SETTINGS           m_settings;

    bool operator==( const FIELD_DEF& aOther ) const = default;

    /// The shape planned with (the first complete one), or null.
    const FIELD_SHAPE* Planned() const;

    /// Snapped points moved to where their footprints are on aBoard.  True when any moved.
    bool FollowSnaps( const BOARD* aBoard );

    /// Every point moved by aDelta (snapped points too: their offsets are kept).
    void Move( const VECTOR2I& aDelta );

    std::string ToJson() const;
    bool        FromJson( const std::string& aJson );
};


/// The footprint a snap names on aBoard (UUID, then reference), or null.
FOOTPRINT* FieldSnapFootprint( const BOARD* aBoard, const FIELD_SNAP& aSnap );

/// A snap of aPoint to aFootprint.
FIELD_SNAP FieldMakeSnap( const FOOTPRINT* aFootprint, const VECTOR2I& aPoint );

/// Where a snap is now.
VECTOR2I FieldSnapPoint( const FOOTPRINT* aFootprint, const FIELD_SNAP& aSnap );

/// The footprint under aPos (in its courtyard, else its box; the smallest of several), or null.
FOOTPRINT* FieldFootprintAt( const BOARD* aBoard, const VECTOR2I& aPos );


/**
 * The gestures of the Route Field tool on a field's shapes, apart from the canvas (so they are
 * tested headless).  One shape per field in this version: a new hub or stroke replaces it.
 */
class FIELD_EDITOR
{
public:
    explicit FIELD_EDITOR( FIELD_DEF& aDef ) : m_def( aDef ) {}

    /// Drop a hub at aPos; on a footprint (aOn) it snaps to the footprint's centre.
    void DropHub( const VECTOR2I& aPos, const FOOTPRINT* aOn );

    /// The pen: a click.  The first starts a stroke (replacing the shape); an end clicked on a
    /// footprint snaps to it.  aOn: the footprint under the click, or null.
    void PenClick( const VECTOR2I& aPos, const FOOTPRINT* aOn );

    /// Where the pen would put its next point (the rubber band), or nothing.
    void PenHover( const std::optional<VECTOR2I>& aPos ) { m_hover = aPos; }

    /// End the stroke (double-click, Enter).  A last point on a footprint snaps to it.  False
    /// when the stroke had fewer than two points (it is dropped).
    bool PenFinish( const FOOTPRINT* aLastOn = nullptr );

    bool Drawing() const { return m_drawing; }

    /// The handle nearest aPos within aReach: shape and point index.
    std::optional<std::pair<int, int>> HitHandle( const VECTOR2I& aPos, int aReach ) const;

    /// Move a point (a drag).  A snapped point dragged loses its snap unless dropped on a
    /// footprint (aOn): then it snaps there.
    void MovePoint( int aShape, int aIndex, const VECTOR2I& aPos, const FOOTPRINT* aOn );

    /// Delete a point; a hub or a stroke left with one point goes entirely.
    void DeletePoint( int aShape, int aIndex );

    /// Delete everything drawn.
    void Clear();

    const std::optional<VECTOR2I>& Hover() const { return m_hover; }

private:
    FIELD_DEF&              m_def;
    bool                    m_drawing = false;
    std::optional<VECTOR2I> m_hover;
};

#endif // FIELD_DEF_H
