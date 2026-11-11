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
class wxChoice;
class wxListBox;
class wxRadioBox;
class wxScrolledWindow;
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
    std::function<void( const BOX2I& )>    m_zoomTo;           ///< A net left out clicked.
};


/**
 * The Route Field pane: a pane of the board editor's frame, in the Properties pane's place
 * while Route Field is active (as the Braid pane is).  The tool to draw with (hub or pen),
 * the layer roles, the spacing (lengths in the frame's units, 0 for "from the rules", the
 * rules' value shown beside), the marked nets and the rails, and the meters: connections,
 * lanes and hops used at the busiest cut against room, pads that cannot get out, nets left
 * out with the reason (click one to zoom to it).  Route and Clear.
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

private:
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
    std::vector<PCB_LAYER_ID> m_layerIds;            ///< The choices' layers (after "default").
    std::vector<LENGTH>       m_lengths;
    wxTextCtrl*               m_markedNets = nullptr;
    wxTextCtrl*               m_markedClasses = nullptr;
    wxTextCtrl*               m_rails = nullptr;
    wxStaticText*             m_meters = nullptr;
    wxStaticText*             m_status = nullptr;
    wxListBox*                m_left = nullptr;
    std::vector<BOX2I>        m_leftBoxes;
    bool                      m_syncing = false;
};

#endif // FIELD_PANEL_H
