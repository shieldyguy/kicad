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
class FIELD_WORKER;
class PCB_EDIT_FRAME;
class PCB_ROUTE_FIELD;
struct FIELD_RESULT;


/**
 * Route Field: the person draws the field on the board and the board routes from it.
 *
 * Gestures on the canvas: with the hub (H in the pane), a click on a part or on empty space
 * drops a hub (on a part it snaps to it and follows it); with the pen, clicks add points (the
 * corners round themselves), a double-click or Enter ends the stroke, and an end clicked on a
 * part snaps to it.  Dragging a handle moves it; Delete removes the one under the cursor (or
 * the pen's last point); Esc ends a stroke being drawn, then leaves.  Enter (or Route in the
 * pane) plans and commits: the field and its copper, one undo step.
 *
 * The field shows at once as a faint overlay (lanes and hops, the planned copper, dots,
 * problem pads ringed), and the Field pane's meters follow.  Planning runs on a worker thread
 * (FIELD_WORKER), so the canvas stays live: a drag redraws the lanes and hops at once and asks
 * for a plan at every move (the newest request wins), and once more on release.
 *
 * One field per board: Route Field on a board that has one edits it.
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

    /// The shape changed: the overlay's families at once, then a plan.
    void shapeChanged();

    void submit();
    void planned( std::shared_ptr<FIELD_RESULT> aResult );

    void updateOverlay();
    void updatePanel();

    /// Plan (waiting for the worker if it is busy) and commit.  False with a message when
    /// there is nothing to commit.
    bool route();

    void connectPanel();
    void zoomTo( const BOX2I& aBox );

    PCB_EDIT_FRAME* editFrame() const;

    FIELD_DEF                          m_def;
    FIELD_EDITOR                       m_editor;
    int                                m_tool = 0;   ///< 0 hub, 1 pen.
    std::optional<FIELD_DEF>           m_beforePen;  ///< To cancel a stroke being drawn.

    std::shared_ptr<FIELD_SCENE>       m_scene;
    std::unique_ptr<FIELD_WORKER>      m_worker;
    uint64_t                           m_asked = 0;  ///< The newest request's id.
    std::shared_ptr<FIELD_RESULT>      m_result;     ///< The newest plan come back.
    std::optional<FIELD_METERS>        m_meters;
    FIELD_FAMILIES                     m_families;

    std::unique_ptr<FIELD_OVERLAY>     m_overlay;
    std::optional<std::pair<int, int>> m_hover;      ///< The handle under the cursor.
    std::shared_ptr<int>               m_alive;      ///< Guards the worker's calls back.
    bool                               m_running = false;
};

#endif // ROUTE_FIELD_TOOL_H
