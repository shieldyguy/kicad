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

#ifndef ROUTE_FIELD_TOOL_H
#define ROUTE_FIELD_TOOL_H

#include <memory>
#include <optional>

#include <tools/pcb_tool_base.h>

#include "field_def.h"
#include "field_scene.h"

class FIELD_OVERLAY;
class FIELD_PROJECT_SETTINGS;
class FIELD_WORKER;
class PAD;
class PCB_EDIT_FRAME;
class PCB_ROUTE_FIELD;
struct FIELD_RESULT;


/**
 * Route Field: the person draws the field on the board and the board routes from it.
 *
 * Gestures on the canvas: with the hub (C), each click drops another hub; with the pen (I),
 * each stroke is another one: clicks add points (the corners round themselves), a double-click
 * or Enter ends the stroke.  Shapes do not belong to parts: a part moved leaves them where they
 * are.  A stroke started on a hub's handle is its tail.  S turns the selected stroke's free ends
 * round or open.  A click on a shape selects it (its settings show in the pane); dragging
 * a handle moves it, dragging a stroke moves the stroke; Delete removes the handle under the
 * cursor, else the selected shape; Esc ends a stroke being drawn, then lets go of the
 * selection, then leaves.  Enter (or Route in the pane) plans and commits: the field and its
 * copper, one undo step.  The blend dial in the pane melts the shapes into one another.
 *
 * The field shows at once as a faint overlay (lanes and hops from the grid contract, the
 * bands' lanes, saddles, the planned copper, dots, problem pads ringed), and the Field pane's
 * meters and problems follow.  The field's own copper on the board is hidden while it is
 * edited (the overlay shows the plan).  Planning runs on a worker thread (FIELD_WORKER), so
 * the canvas stays live: a drag (or the blend dial) redraws the lanes and hops at once and
 * asks for a warm plan at every move (the newest request wins: each net's last lane and dots
 * tried first, one round), and a cold plan (every round) on release; only a cold plan is
 * committed, and only after the self-check (fp::copper_joins) has counted what its copper
 * really joins.
 *
 * Bands: a tail's band carries the nets named for it.  The tool keeps the board's selection
 * as it was when the tool started (the nets of its pads, tracks, vias, zones and footprints'
 * pads, and the nets highlighted, as the net inspector highlights the nets picked in it): its
 * clicks draw, so pads cannot be selected while it runs.  With a tail selected:
 *  - J with the cursor on a pad: that pad's net onto the band, or off it if it was on (a band
 *    left with no nets is gone);
 *  - else J: the band's nets become the kept selection's (replacing any it had), and the kept
 *    selection is used up;
 *  - else J on a band: the band is gone;
 *  - else the pane says to select the nets' pads first.
 * Peels: with a band selected, Shift+J with the cursor on a pad of one of its nets: that net
 * leaves the band on the way (for its pad nearest the band), or rides it again.
 *
 * One field per board: Route Field on a board that has one edits it.  A new field starts from
 * the settings the project kept (FIELD_PROJECT_SETTINGS).
 */
class ROUTE_FIELD_TOOL : public PCB_TOOL_BASE
{
public:
    ROUTE_FIELD_TOOL();
    ~ROUTE_FIELD_TOOL() override;

    bool Init() override;
    void Reset( RESET_REASON aReason ) override;

    /// Route Field (the action): the board's field edited, or a new one.
    int Start( const TOOL_EVENT& aEvent );

    /// A field reopened (double-click, E): the event's parameter, a PCB_GENERATOR*.
    int EditField( const TOOL_EVENT& aEvent );

private:
    void setTransitions() override;

    int run( PCB_ROUTE_FIELD* aField );

    PCB_ROUTE_FIELD* boardField() const;

    /// The board or the settings changed: a new scene, then a plan.
    void sceneChanged();

    /// The shapes changed: the overlay's families at once, then a plan (aPlan false: the
    /// families only, as while a stroke is drawn).  aWarm: a step of a drag (a handle, a
    /// stroke, the blend dial): planned warm, fast and steady; the release plans cold.
    void shapeChanged( bool aPlan = true, bool aWarm = false );

    void submit( bool aWarm = false );
    void planned( std::shared_ptr<FIELD_RESULT> aResult );

    void updateOverlay();
    void updatePanel();
    void showShape();

    /// The routed field's copper hidden (while it is edited) or shown again.
    void hideCopper( bool aHide );

    /// Plan (waiting for the worker if it is busy) and commit.  False with a message when
    /// there is nothing to commit.
    bool route();

    void connectPanel();
    void zoomTo( const BOX2I& aBox );

    /// The project's kept settings (attached to the project file in use).
    FIELD_PROJECT_SETTINGS* projectSettings();
    void keepSettings();

    PCB_EDIT_FRAME* editFrame() const;

    /// The nets of the board's selection and of the highlighted nets, in the order met.
    std::vector<wxString> selectedNets();

    /// The pad under aPos with a net, or null.
    const PAD* padAt( const VECTOR2I& aPos ) const;

    /// J (aShift: Shift+J) with the cursor at aPos.
    void bandKey( const VECTOR2I& aPos, bool aShift );

    FIELD_DEF                          m_def;
    FIELD_EDITOR                       m_editor;
    int                                m_tool = 0;   ///< 0 hub, 1 pen.

    std::shared_ptr<FIELD_SCENE>       m_scene;
    FIELD_SHAPES                       m_shapes;     ///< The shapes as planned now.
    std::unique_ptr<FIELD_WORKER>      m_worker;
    uint64_t                           m_asked = 0;  ///< The newest request's id.
    wxString                           m_progress;   ///< The cold plan's stage and
                                                     ///< connections so far, while planning.
    std::shared_ptr<FIELD_RESULT>      m_result;     ///< The newest plan come back.
    std::optional<FIELD_METERS>        m_meters;
    FIELD_FAMILIES                     m_families;

    std::unique_ptr<FIELD_OVERLAY>     m_overlay;
    std::optional<std::pair<int, int>> m_hover;      ///< The handle under the cursor.
    std::vector<KIID>                  m_hidden;     ///< The copper hidden while editing.
    std::shared_ptr<int>               m_alive;      ///< Guards the worker's calls back.
    bool                               m_running = false;

    std::vector<wxString>              m_picked;     ///< The nets selected when the tool
                                                     ///< started (J makes a band of them).
    wxString                           m_note;       ///< A word for the pane, until the next
                                                     ///< change.

    std::unique_ptr<FIELD_PROJECT_SETTINGS> m_projectSettings;
};

#endif // ROUTE_FIELD_TOOL_H
