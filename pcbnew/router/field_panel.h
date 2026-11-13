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
#include <memory>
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
        wxStaticText*         m_label = nullptr;
        wxTextCtrl*           m_text = nullptr;
    };

    void onCharHook( wxKeyEvent& aEvent );
    void blendLabel();

    struct LENGTH
    {
        double FIELD_SETTINGS::*     m_member;
        wxTextCtrl*                  m_text = nullptr;
        wxStaticText*                m_hint = nullptr;
        std::unique_ptr<UNIT_BINDER> m_binder;
    };

    void build();
    void changed();
    void giveBackFocus();

    EDA_DRAW_FRAME*           m_frame;
    FIELD_PANEL_EVENTS        m_events;
    wxScrolledWindow*         m_scroll = nullptr;
    wxRadioBox*               m_tool = nullptr;
    wxChoice*                 m_layer[4] = { nullptr, nullptr, nullptr, nullptr };
    wxChoice*                 m_stack = nullptr;         ///< Default, lanes on In2, power plane.
    wxTextCtrl*               m_powerNet = nullptr;      ///< The plane's rail (empty: default).
    wxTextCtrl*               m_planeNets = nullptr;     ///< Rails pinned to a region.
    wxTextCtrl*               m_trackNets = nullptr;     ///< Rails pinned to tracks.
    wxTextCtrl*               m_planeGrow = nullptr;     ///< How far a region grows ...
    std::unique_ptr<UNIT_BINDER> m_planeGrowBinder;      ///< ... in the frame's units ...
    wxCheckBox*               m_planeFill = nullptr;     ///< ... or as far as it reaches.
    std::vector<LENGTH>       m_planeLengths;            ///< The other pour lengths: neck,
                                                         ///< min width, background paths,
                                                         ///< bridge, sliver, bays closed,
                                                         ///< via antipad gap.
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
    wxStaticText*             m_strengthLabel = nullptr;
    wxTextCtrl*               m_strength = nullptr;   ///< The selected shape's strength.
    bool                      m_shapeShown = false;
    bool                      m_syncing = false;
};

#endif // FIELD_PANEL_H
