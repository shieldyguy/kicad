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

#ifndef FIELD_PANEL_H
#define FIELD_PANEL_H

#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <layer_ids.h>
#include <math/box2.h>
#include <wx/panel.h>

#include "field_def.h"

class BOARD;
class EDA_DRAW_FRAME;
class UNIT_BINDER;
class wxButton;
class wxCheckBox;
class wxChoice;
class wxListBox;
class wxRadioBox;
class wxScrolledWindow;
class wxSlider;
class wxStaticText;
class wxTextCtrl;
struct FIELD_METERS;
struct FIELD_SCENE;


/// What the Field pane asks of the Route Field tool.
struct FIELD_PANEL_EVENTS
{
    std::function<void()>                  m_settingsChanged;  ///< Read() has new values.
    std::function<void( int )>             m_tool;             ///< 0 hub, 1 pen.
    std::function<void()>                  m_route;
    std::function<void()>                  m_clear;
    std::function<void( const BOX2I& )>    m_zoomTo;           ///< A problem clicked.

    /// The blend dial moved (mm): aFinal false while it is dragged (the overlay follows),
    /// true when it is let go (the plan follows).
    std::function<void( double, bool )>    m_blend;

    /// The selected shape's settings changed (ReadShape() has them).
    std::function<void()>                  m_shapeChanged;
};


/**
 * A control of the Route Field pane: a stable name (the field file's key where it has one), the
 * heading it sits under, and whether the pane shows it.
 */
struct FIELD_PANE_CONTROL
{
    const char* m_key;
    const char* m_heading;   ///< "draw", "blend", "shape", "meters", "layers", "spacing", ...
    bool        m_shown;     ///< In front of the user by default.
};

/**
 * The pane's controls, in the order shown.  Shown: what changes the look of the copper and the
 * run (the tool, Route and Clear, the blend, a stroke's ends and bend, a band's pitch, the
 * stack and its plane net, the pitch, track and radii, the marked nets, Move parts) and the
 * meters.  Hidden: the engine's tuning and the rules' overrides (clearance, via, drill, the
 * layer roles one by one, the hub radius, marked classes, rail widths, the band's finer
 * lengths, Keep back parts clear, the budget).  A hidden setting keeps its value, is saved with
 * the field and the project, and is set from the field file and kicad-cli as before; the
 * advanced config's RouteShowAllOptions shows every control.
 */
const std::vector<FIELD_PANE_CONTROL>& FieldPaneControls();

/// Whether the pane shows the control aKey (aShowAll: every one; an unknown key: shown).
bool FieldPaneShows( const std::string& aKey, bool aShowAll );


/**
 * The Route Field pane: a pane of the board editor's frame, in the Properties pane's place
 * while Route Field is active (as the Braid pane is).  The tool to draw with (hub or pen),
 * the blend dial (a length in the frame's units: the overlay follows while it is dragged, the
 * plan when it is let go), the selected shape (its ends, its band, its lengths), the layer
 * roles, the spacing (lengths in the frame's units, 0 for "from the rules", the rules' value
 * shown beside), the marked nets and the rails, and the meters: connections, lanes and hops
 * used at the busiest cut against room, the share of the ground plane cut and its longest
 * slot, the joins at vias and how many are rounded, the bands (with the pin swaps that would
 * remove their crossings, in words), and the problems (pads that cannot get out, nets left out
 * and why, saddles, plane slots, band crossings with the nets named; click one to zoom to it).  Route and Clear.  Keys pressed while the pane has the focus (and nothing is being
 * typed) go to the canvas, as the Braid pane's do.
 */
class FIELD_PANEL : public wxPanel
{
public:
    FIELD_PANEL( wxWindow* aParent, EDA_DRAW_FRAME* aFrame );
    ~FIELD_PANEL() override;

    void SetEvents( FIELD_PANEL_EVENTS aEvents ) { m_events = std::move( aEvents ); }

    /// Show aSettings for aBoard (its copper layers offered), and the tool in use.
    void ShowSettings( const FIELD_SETTINGS& aSettings, const BOARD* aBoard, int aTool );

    /// The settings as the controls have them (aBase for what the pane does not show).
    FIELD_SETTINGS ReadSettings( const FIELD_SETTINGS& aBase ) const;

    /// The meters: of a plan (null: none yet), and in words what is going on.
    void ShowMeters( const FIELD_METERS* aMeters, const FIELD_SCENE* aScene,
                     const wxString& aStatus );

    /// The blend dial at aMm (no event).
    void ShowBlend( double aMm );

    /// The selected shape (null: none) and in words what it is.
    void ShowShape( const FIELD_SHAPE* aShape, const wxString& aDescription );

    /// The selected shape's settings as the controls have them, into aShape.
    void ReadShape( FIELD_SHAPE& aShape ) const;

    /// The blend dial's range, mm, and its step.
    static constexpr double BLEND_MAX = 20.0;
    static constexpr double BLEND_STEP = 0.25;

private:
    struct SHAPE_LENGTH
    {
        double FIELD_SHAPE::* m_member;
        double                m_auto;       ///< The value that means "the planner's choice".
        bool                  m_hub;        ///< Shown for a hub (else for a stroke).
        bool                  m_band;       ///< Shown only for a band.
        bool                  m_pane;       ///< In the pane at all (FieldPaneShows()).
        wxStaticText*         m_label = nullptr;
        wxTextCtrl*           m_text = nullptr;
    };

    void onCharHook( wxKeyEvent& aEvent );
    void blendLabel();

    struct LENGTH
    {
        double FIELD_SETTINGS::*     m_member;
        bool                         m_pane = true;   ///< Shown (FieldPaneShows()).
        wxTextCtrl*                  m_text = nullptr;
        wxStaticText*                m_hint = nullptr;
        std::unique_ptr<UNIT_BINDER> m_binder;
    };

    void build();
    void changed();

    /// The pane shows the control aKey (FieldPaneShows(), with RouteShowAllOptions).
    bool shows( const std::string& aKey ) const;

    /// aWindows are the control aKey's (its label, its units): hidden with it.
    void keyed( const std::string& aKey, std::initializer_list<wxWindow*> aWindows );

    /// The controls not shown hidden, and the headings left with nothing under them.
    void hideUnshown();
    void giveBackFocus();

    EDA_DRAW_FRAME*           m_frame;
    bool                      m_showAll = false;     ///< RouteShowAllOptions.
    std::map<std::string, std::vector<wxWindow*>> m_keyed;     ///< A control's windows.
    std::map<std::string, wxWindow*>              m_headings;  ///< By FIELD_PANE_CONTROL heading.
    FIELD_PANEL_EVENTS        m_events;
    wxScrolledWindow*         m_scroll = nullptr;
    wxRadioBox*               m_tool = nullptr;
    wxChoice*                 m_layer[4] = { nullptr, nullptr, nullptr, nullptr };
    wxChoice*                 m_stack = nullptr;         ///< Default, lanes on In2, power plane.
    wxTextCtrl*               m_powerNet = nullptr;      ///< The plane's rail (empty: default).
    wxStaticText*             m_stackWhy = nullptr;      ///< The stack in use, and why.
    std::vector<PCB_LAYER_ID> m_layerIds;            ///< The choices' layers (after "default").
    std::vector<LENGTH>       m_lengths;
    wxTextCtrl*               m_markedNets = nullptr;
    wxTextCtrl*               m_markedClasses = nullptr;
    wxCheckBox*               m_moveParts = nullptr;
    wxCheckBox*               m_keepBackClear = nullptr;
    wxTextCtrl*               m_budget = nullptr;    ///< Seconds (0: none).
    wxTextCtrl*               m_rails = nullptr;
    wxStaticText*             m_meters = nullptr;
    wxStaticText*             m_status = nullptr;
    wxListBox*                m_left = nullptr;
    std::vector<BOX2I>        m_leftBoxes;
    wxSlider*                 m_blend = nullptr;
    wxStaticText*             m_blendValue = nullptr;
    wxStaticText*             m_shapeLabel = nullptr;
    wxCheckBox*               m_roundStart = nullptr;
    wxCheckBox*               m_roundEnd = nullptr;
    wxStaticText*             m_band = nullptr;     ///< The band's nets by name.
    std::vector<SHAPE_LENGTH> m_shapeLengths;
    bool                      m_shapeShown = false;
    bool                      m_syncing = false;
};

#endif // FIELD_PANEL_H
