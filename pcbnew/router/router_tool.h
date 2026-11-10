/*
 * KiRouter - a push-and-(sometimes-)shove PCB router
 *
 * Copyright (C) 2013-2017 CERN
 * Copyright The KiCad Developers, see AUTHORS.txt for contributors.
 * Author: Tomasz Wlostowski <tomasz.wlostowski@cern.ch>
 * Author: Maciej Suminski <maciej.suminski@cern.ch>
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

#ifndef __ROUTER_TOOL_H
#define __ROUTER_TOOL_H

#include "pns_tool_base.h"
#include <board_design_settings.h>

#include <optional>

#include <wx/weakref.h>

#include "braid_panel.h"

class BRAID_OVERLAY;
class BRAID_SETTINGS;
class EDIT_POINTS;
class FOOTPRINT;
class PCB_SELECTION_TOOL;

namespace PNS
{
class BRAID_PLACER;
}
class PCB_VIA;


// A stacked drop armed during a route, expanded into a stack when the route finishes.
struct PENDING_STACK_EXPANSION
{
    PCB_LAYER_ID     m_Start;
    PCB_LAYER_ID     m_End;
    int              m_Net;
    VIA_STACK_PRESET m_Preset;

    std::optional<VECTOR2I> m_Pos;
};


/**
 * Preset a route's stacked drop wants for @a aVia, or nullptr when the via is not one of
 * them. Vias in @a aPreRoute already existed, so the route did not create them.
 */
const VIA_STACK_PRESET* MatchPendingStackExpansion( PCB_VIA* aVia, const std::set<KIID>& aPreRoute,
                                                    const std::vector<PENDING_STACK_EXPANSION>& aPending );


/**
 * Layer a microvia stack drop lands on when invoked on @a aCurrent. A preset places only from
 * its own terminals: the start layer runs the span, the end layer runs it back.
 * UNDEFINED_LAYER anywhere else.
 */
PCB_LAYER_ID ViaStackTargetLayer( PCB_LAYER_ID aStart, PCB_LAYER_ID aEnd, PCB_LAYER_ID aCurrent );


class PCB_EDIT_FRAME;

class ROUTER_TOOL : public PNS::TOOL_BASE
{
public:
    ROUTER_TOOL();
    ~ROUTER_TOOL();

    bool Init() override;
    void Reset( RESET_REASON aReason ) override;

    int MainLoop( const TOOL_EVENT& aEvent );

    /**
     * Edit an accepted braid again (the event's parameter, a PCB_BRAID as PCB_GENERATOR*): the
     * braid mode on its definition, handles and panel as they were, its own copper out of the
     * way of the checks.  Accepting replaces its copper in place, one undo step; Esc leaves it.
     */
    int EditBraid( const TOOL_EVENT& aEvent );

    int RouteSelected( const TOOL_EVENT& aEvent );
    int OptimizeSelected( const TOOL_EVENT& aEvent );

    int InlineBreakTrack( const TOOL_EVENT& aEvent );
    bool CanInlineDrag( int aDragMode );
    int InlineDrag( const TOOL_EVENT& aEvent );

    /**
     * Drag a footprint so its anchor lands on \a aAnchor with the router, as InlineDrag does
     * under the mouse, in one call: start, one move, fix, stop.  Its tracks follow; with
     * \a aShove another net's line under a moved pad is walked around the pads and what the
     * lines hit is shoved aside.  Commits one undo step on success, nothing otherwise.
     *
     * @param aAllowCut when nothing else clears the way, take up the footprint's own tracks
     *                  (those that would follow it) and let only its pads shove; the caller
     *                  lays those nets again.
     * @param aWhy why not, when it returns false.
     * @param aWalked the footprint's own lines walked around its other pads.
     * @param aCut lines taken up.
     * @return true when the drag was committed.
     */
    bool DragFootprintTo( FOOTPRINT* aFootprint, const VECTOR2I& aAnchor, bool aShove, bool aAllowCut,
                          wxString& aWhy, int& aWalked, int& aCut );

    int SelectCopperLayerPair( const TOOL_EVENT& aEvent );
    int DpDimensionsDialog( const TOOL_EVENT& aEvent );
    int SettingsDialog( const TOOL_EVENT& aEvent );
    int ChangeRouterMode( const TOOL_EVENT& aEvent );
    int CycleRouterMode( const TOOL_EVENT& aEvent );
    int CustomTrackWidthDialog( const TOOL_EVENT& aEvent );

    PNS::PNS_MODE GetRouterMode();

    /**
     * Layer the next route must start on, used by the microvia stack handoff. One shot, so
     * only the primed resume is affected and a normal route start still follows the snap.
     */
    void SetViaStackResumeLayer( PCB_LAYER_ID aLayer ) { m_viaStackResumeLayer = aLayer; }

    /**
     * @brief Returns whether routing is currently active.
     *
     * @return True if actively routing, false if not routing or
     *         tool is activated and idle.
     */
    bool RoutingInProgress();

    void setTransitions() override;

    // A filter for narrowing a collection representing a simple corner
    // or a non-fanout-via to a single PCB_TRACK item.
    static void NeighboringSegmentFilter( const VECTOR2I& aPt, GENERAL_COLLECTOR& aCollector,
                                          PCB_SELECTION_TOOL* aSelTool );

    void UpdateMessagePanel();

    /// In Route Braid, refresh the message panel when the bundle's status has changed.
    void updateBraidStatus();

    /// What an event did to a braid being edited.
    enum class BRAID_EDIT
    {
        NOT_HANDLED,   ///< Not an editing event: the routing loop handles it as usual.
        HANDLED,
        ACCEPT         ///< Commit the bundle.
    };

private:
    void performRouting( VECTOR2D aStartPosition );
    void performDragging( int aMode = PNS::DM_ANY );
    void breakTrack();
    void restoreSelection( const PCB_SELECTION& aOriginalSelection );

    void handleCommonEvents( TOOL_EVENT& evt );
    int handleLayerSwitch( const TOOL_EVENT& aEvent, bool aForceVia );
    int handlePnSCornerModeChange( const TOOL_EVENT& aEvent );

    // Returns the board layer ID for the start layer of the router
    PCB_LAYER_ID getStartLayer( const PNS::ITEM* aItem );

    void switchLayerOnViaPlacement();
    void updateSizesAfterRouterEvent( int targetLayer, const VECTOR2I& aPos );

    int onLayerCommand( const TOOL_EVENT& aEvent );
    int onViaCommand( const TOOL_EVENT& aEvent );
    int onViaStackCommand( const TOOL_EVENT& aEvent );

    /// Build and commit a staggered via stack queued during routing (after the PNS world is gone).
    void commitPendingViaStack();

    /// Remember where the placer is about to leave the newest drop's via.
    void recordPendingStackViaPos();

    int onTrackViaSizeChanged( const TOOL_EVENT& aEvent );

    /// The braid placer while it edits a bundle, else null.
    PNS::BRAID_PLACER* braidEditing() const;

    /// The braid placer while it draws or edits a bundle, else null.
    PNS::BRAID_PLACER* braidBundle() const;

    /**
     * A layer or via command while a braid bundle is drawn or edited: the layer keys pick the
     * bundle's other layer (+/- and the layer toggle cycle through the enabled copper layers
     * but the front one, a direct layer key names it); via commands mean nothing to a bundle.
     * True when the command was the bundle's, so the single-track handling must not run.
     */
    bool braidLayerCommand( const TOOL_EVENT& aEvent, bool aForceVia );

    /**
     * The braid panel (BRAID_PANEL, the frame's pane in the Properties pane's place): shown
     * while Route Braid is active, with the bundle's values while a bundle is drawn or edited,
     * its controls disabled between bundles, hidden when the tool ends (aShow false).
     */
    void showBraidPanel( bool aShow );

    /// How the braid panel's changes reach the routing loop: at once while it waits.
    BRAID_PANEL_LINK braidPanelLink();

    /// The board editor's frame, where the braid pane is (none in the footprint editor).
    PCB_EDIT_FRAME* braidFrame() const;

    /// The braid pane is on screen.
    bool braidPanelShown() const;

    /// Show the braid pane or hide it, from the menus (it is back at the next Route Braid).
    void toggleBraidPanel();

    /// Bring the braid panel up to date with the bundle in hand (or none) and take the values
    /// into the project's braid settings.
    void syncBraidPanel();

    /// A braid panel control moved: change the bundle in hand, one edit step per change.
    void handleBraidPanel( const BRAID_PANEL_CHANGE& aChange );

    /// The project's braid settings (BRAID_SETTINGS), attached to the project file in use.
    BRAID_SETTINGS* braidSettings();

    /// Handles, keys and clicks while a braid bundle is edited (Route Braid after drawing).
    BRAID_EDIT handleBraidEdit( TOOL_EVENT& aEvent );

    /// Show the editing handles for the bundle as it is now, or remove them when not editing.
    void updateBraidHandles();

    /**
     * The braid handle a press at aPos would grab, or -1.  Indices: the spine vertices, then
     * the stages (a stage by its pill or anywhere on the bundle within its window), then the
     * dive vias (m_braidVias).  Where they overlap a spine vertex wins, then a dive via, then a
     * stage; the nearest of a kind.
     */
    int braidHandleAt( const VECTOR2I& aPos ) const;

    /**
     * The handle index of the bundle's layer change pill (after the peel handles), or -1 when
     * the bundle on show changes no layer.  Its EDIT_POINT follows the stage pills.
     */
    int braidLayerHandle() const;

    /// How far from the bundle's spine a press at aPos still counts as on the bundle: its
    /// width there, as the lanes stand spread or tight.
    int braidReach( const VECTOR2I& aPos ) const;

    /// A regroup drag: show the regrouping whose drop target aPos is over.
    void braidRegroupTo( PNS::BRAID_PLACER* aPlacer, const VECTOR2I& aPos );

    bool prepareInteractive( VECTOR2D aStartPosition );
    bool finishInteractive();
    void saveRouterDebugLog();

private:
    std::shared_ptr<ACTION_MENU> m_diffPairMenu;
    std::shared_ptr<ACTION_MENU> m_trackViaMenu;

    // These are in board layer ID format and must be converted to PNS layer ID format
    // when used with the PNS interface.
    PCB_LAYER_ID                 m_lastTargetLayer;
    PCB_LAYER_ID                 m_originalActiveLayer;
    PCB_LAYER_ID                 m_viaStackResumeLayer;

    bool                         m_inRouterTool;         // Re-entrancy guard
    bool                         m_inRouteSelected;

    bool                         m_startWithVia;         // User pressed V before routing started

    std::vector<KIID>            m_braidPads;            // Pads selected when Route Braid began
    KIID                         m_braidReopen = niluuid; // The braid edited again, or nil
    std::vector<BOARD_ITEM*>     m_braidHidden;          // Its copper, hidden while edited
    wxString                     m_braidStatus;          // The braid status last shown
    size_t                       m_braidVertices = 0;    // Spine vertices when last counted
    bool                         m_braidCount = false;   // Count collisions at the next update

    // Editing a braid bundle: handles on the spine's vertices, then one pill per stage
    std::unique_ptr<EDIT_POINTS> m_braidHandles;
    int                          m_braidHover = -1;      // Handle under the cursor
    int                          m_braidTouched = -1;    // Handle last clicked or dragged
    int                          m_braidDrag = -1;       // Handle being dragged
    double                       m_braidDragS = 0.0;     // Stage drag: arclength at the start
    double                       m_braidDragNudge = 0.0; // Stage drag: the stage's nudge then
    std::optional<VECTOR2I>      m_braidAddAt;           // Cursor on the bundle, on no handle:
                                                         // where a press adds a spine point
    VECTOR2I                     m_braidCursor;          // Regroup drag: the via in hand
    bool                         m_braidLayerDrag = false; // The layer change pill in hand
                                                         // (m_braidDragS, m_braidDragNudge:
                                                         // the arclength and change then)

    // Dive vias that may be dragged (their nets have another open regrouping), after the
    // vertices and stages
    struct BRAID_VIA_HANDLE
    {
        PNS::NET_HANDLE m_net;
        VECTOR2I        m_pos;
    };

    std::vector<BRAID_VIA_HANDLE>  m_braidVias;
    PNS::NET_HANDLE                m_braidRegroupNet = nullptr; // Net whose via is dragged

    // Peel handles (peel-offs): one per net leaving by a side, after the dive vias
    std::vector<BRAID_VIA_HANDLE>  m_braidPeels;
    std::unique_ptr<BRAID_OVERLAY> m_braidOverlay;    // Via handles, lit targets, marks
    int                            m_braidMarks = 0;  // Marks last drawn, for the trace

    // The braid panel and the project's braid settings it keeps
    wxWeakRef<BRAID_PANEL>          m_braidPanel;
    std::unique_ptr<BRAID_SETTINGS> m_braidSettings;
    BRAID_PANEL_APPLY               m_braidApply;              // Panel changes, and a run's step
    bool                            m_braidWaiting = false;    // The routing loop waits for events

    // A staggered via stack queued mid-route, committed after the PNS world is torn down.
    bool         m_pendingViaStack = false;
    VECTOR2I     m_pendingStackHead;
    PCB_LAYER_ID m_pendingStackStart = UNDEFINED_LAYER;
    PCB_LAYER_ID m_pendingStackEnd = UNDEFINED_LAYER;

    // Stacked drops armed during this route, expanded into stacks when the route finishes.
    std::vector<PENDING_STACK_EXPANSION> m_pendingStackedExpansions;

    bool m_stackDropAwaitingVia = false;

    // Vias already expandable when the first drop was armed; the route did not create these.
    std::set<KIID> m_preRouteExpandableVias;
};

#endif
