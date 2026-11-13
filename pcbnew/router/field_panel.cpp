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

#include "field_panel.h"

#include <algorithm>

#include <base_units.h>
#include <board.h>
#include <eda_draw_frame.h>
#include <class_draw_panel_gal.h>
#include <widgets/unit_binder.h>

#include <wx/button.h>
#include <wx/checkbox.h>
#include <wx/choice.h>
#include <wx/listbox.h>
#include <wx/radiobox.h>
#include <wx/scrolwin.h>
#include <wx/sizer.h>
#include <wx/slider.h>
#include <wx/statline.h>
#include <wx/stattext.h>
#include <wx/textctrl.h>
#include <wx/tokenzr.h>

#include "field_scene.h"


FIELD_PANEL::FIELD_PANEL( wxWindow* aParent, EDA_DRAW_FRAME* aFrame ) :
        wxPanel( aParent ),
        m_frame( aFrame )
{
    build();
}


FIELD_PANEL::~FIELD_PANEL() = default;


void FIELD_PANEL::build()
{
    wxBoxSizer* outer = new wxBoxSizer( wxVERTICAL );

    m_scroll = new wxScrolledWindow( this, wxID_ANY, wxDefaultPosition, wxDefaultSize,
                                     wxVSCROLL );
    m_scroll->SetScrollRate( 0, 10 );

    wxBoxSizer* col = new wxBoxSizer( wxVERTICAL );
    const int   gap = FromDIP( 4 );

    auto heading = [&]( const wxString& aText )
                   {
                       wxStaticText* t = new wxStaticText( m_scroll, wxID_ANY, aText );
                       t->SetFont( t->GetFont().Bold() );
                       col->Add( t, 0, wxLEFT | wxRIGHT | wxTOP, gap * 2 );
                   };

    // Draw with: a hub or the pen; Route and Clear
    {
        wxArrayString tools;
        tools.Add( _( "Hub (C)" ) );
        tools.Add( _( "Pen (I)" ) );
        m_tool = new wxRadioBox( m_scroll, wxID_ANY, _( "Draw" ), wxDefaultPosition,
                                 wxDefaultSize, tools, 2, wxRA_SPECIFY_COLS );
        m_tool->SetToolTip( _( "Hub (C): each click drops another hub.  Pen (I): each stroke "
                               "is another one; click points, double-click or Enter ends it.  "
                               "Shapes stay where they are put when parts move.  Start a stroke "
                               "on a hub's handle to pull a tail out of it.  A tail carries a "
                               "band of the nets named: select their pads before Route Field, "
                               "then J; J on a pad adds or removes its net; Shift+J on a pad "
                               "peels its net off on the way.  S: the selected "
                               "stroke's free ends round or open.  Click a shape to select "
                               "it, drag a handle (or a stroke) to move it, Delete removes the "
                               "handle under the cursor or the selected shape." ) );
        col->Add( m_tool, 0, wxEXPAND | wxALL, gap );

        m_tool->Bind( wxEVT_RADIOBOX,
                      [this]( wxCommandEvent& )
                      {
                          if( !m_syncing && m_events.m_tool )
                              m_events.m_tool( m_tool->GetSelection() );

                          giveBackFocus();
                      } );

        wxBoxSizer* buttons = new wxBoxSizer( wxHORIZONTAL );
        wxButton*   route = new wxButton( m_scroll, wxID_ANY, _( "Route" ) );
        wxButton*   clear = new wxButton( m_scroll, wxID_ANY, _( "Clear" ) );

        route->SetToolTip( _( "Plan and put the copper on the board (Enter)" ) );
        clear->SetToolTip( _( "Remove what is drawn" ) );
        buttons->Add( route, 1, wxRIGHT, gap );
        buttons->Add( clear, 1 );
        col->Add( buttons, 0, wxEXPAND | wxLEFT | wxRIGHT, gap );

        route->Bind( wxEVT_BUTTON,
                     [this]( wxCommandEvent& )
                     {
                         if( m_events.m_route )
                             m_events.m_route();

                         giveBackFocus();
                     } );
        clear->Bind( wxEVT_BUTTON,
                     [this]( wxCommandEvent& )
                     {
                         if( m_events.m_clear )
                             m_events.m_clear();

                         giveBackFocus();
                     } );
    }

    // The blend dial
    heading( _( "Blend" ) );
    {
        wxBoxSizer* row = new wxBoxSizer( wxHORIZONTAL );

        m_blend = new wxSlider( m_scroll, wxID_ANY, 0, 0, KiROUND( BLEND_MAX / BLEND_STEP ) );
        m_blend->SetToolTip( _( "How much the shapes blend into one another: the width over "
                                "which their lanes melt together (0: crisp seams).  The lanes "
                                "follow while you drag; the plan when you let go.  Lanes never "
                                "come nearer than the pitch." ) );
        m_blendValue = new wxStaticText( m_scroll, wxID_ANY, wxEmptyString, wxDefaultPosition,
                                         wxSize( FromDIP( 70 ), -1 ) );
        row->Add( m_blend, 1, wxALIGN_CENTER_VERTICAL | wxRIGHT, gap );
        row->Add( m_blendValue, 0, wxALIGN_CENTER_VERTICAL );
        col->Add( row, 0, wxEXPAND | wxLEFT | wxRIGHT, gap * 2 );

        auto send = [this]( bool aFinal )
                    {
                        blendLabel();

                        if( !m_syncing && m_events.m_blend )
                            m_events.m_blend( m_blend->GetValue() * BLEND_STEP, aFinal );
                    };

        m_blend->Bind( wxEVT_SCROLL_THUMBTRACK, [send]( wxScrollEvent& ) { send( false ); } );
        m_blend->Bind( wxEVT_SCROLL_THUMBRELEASE,
                       [this, send]( wxScrollEvent& )
                       {
                           send( true );
                           giveBackFocus();
                       } );

        // Keys, clicks on the track, the wheel: each a step, planned at once
        auto step = [send]( wxScrollEvent& ) { send( true ); };

        m_blend->Bind( wxEVT_SCROLL_LINEUP, step );
        m_blend->Bind( wxEVT_SCROLL_LINEDOWN, step );
        m_blend->Bind( wxEVT_SCROLL_PAGEUP, step );
        m_blend->Bind( wxEVT_SCROLL_PAGEDOWN, step );
        m_blend->Bind( wxEVT_SCROLL_TOP, step );
        m_blend->Bind( wxEVT_SCROLL_BOTTOM, step );
    }

    // The selected shape
    heading( _( "Shape" ) );
    {
        m_shapeLabel = new wxStaticText( m_scroll, wxID_ANY, _( "None selected: click one." ) );
        col->Add( m_shapeLabel, 0, wxEXPAND | wxLEFT | wxRIGHT, gap * 2 );

        m_roundStart = new wxCheckBox( m_scroll, wxID_ANY, _( "Round start (S)" ) );
        m_roundEnd = new wxCheckBox( m_scroll, wxID_ANY, _( "Round end (S)" ) );

        for( wxCheckBox* box : { m_roundStart, m_roundEnd } )
        {
            box->SetToolTip( _( "An end round (the lanes wrap round it) or open (the lanes run "
                                "straight on past it).  S over an end's handle turns that end, "
                                "else both.  A tail is always round at its hub." ) );
        }
        m_band = new wxStaticText( m_scroll, wxID_ANY, wxEmptyString );
        m_band->SetToolTip( _( "A tail's band: its lanes a tight bundle, one net each, gathered "
                               "from rings round the hub and fanned into the pads of the part "
                               "where the nets end.  J with pads selected before Route Field: a "
                               "band of their nets; J on a pad: its net on or off; Shift+J on a "
                               "pad: its net peels off on the way." ) );

        wxBoxSizer* ends = new wxBoxSizer( wxHORIZONTAL );
        ends->Add( m_roundStart, 0, wxRIGHT, gap * 2 );
        ends->Add( m_roundEnd, 0 );
        col->Add( ends, 0, wxLEFT | wxRIGHT | wxTOP, gap * 2 );
        col->Add( m_band, 0, wxEXPAND | wxLEFT | wxRIGHT | wxTOP, gap * 2 );

        for( wxCheckBox* box : { m_roundStart, m_roundEnd } )
        {
            box->Bind( wxEVT_CHECKBOX,
                       [this]( wxCommandEvent& )
                       {
                           if( !m_syncing && m_events.m_shapeChanged )
                               m_events.m_shapeChanged();

                           giveBackFocus();
                       } );
        }

        struct ROW
        {
            double FIELD_SHAPE::* member;
            double                autoValue;
            bool                  hub;
            bool                  band;
            wxString              name;
            wxString              tip;
        };

        const ROW rows[] = {
            { &FIELD_SHAPE::m_inner, -1.0, true, false, _( "Inner zone" ),
              _( "Lanes nearer the hub than this are not used (empty: the planner's choice; a "
                 "hub with a band keeps clear of its part's pads)" ) },
            { &FIELD_SHAPE::m_bend, -1.0, false, false, _( "Bend radius" ),
              _( "This stroke's corners rounded at this radius (empty: the Spacing section's "
                 "bend radius)" ) },
            { &FIELD_SHAPE::m_inner, -1.0, false, false, _( "Inner zone" ),
              _( "Lanes nearer the stroke than this are not used (empty: the planner's choice; "
                 "a band's own corridor)" ) },
            { &FIELD_SHAPE::m_bandPitch, 0.0, false, true, _( "Band pitch" ),
              _( "The band's lanes centre to centre (empty: track plus clearance)" ) },
            { &FIELD_SHAPE::m_ringPitch, 0.0, false, true, _( "Ring pitch" ),
              _( "The gather's rings round the hub (empty: twice the band pitch)" ) },
            { &FIELD_SHAPE::m_firstRing, -1.0, false, true, _( "First ring" ),
              _( "The innermost ring round the hub (empty: the hub's inner zone)" ) },
            { &FIELD_SHAPE::m_peel, -1.0, false, true, _( "Peel radius" ),
              _( "The least radius where the rings peel off into the band (empty: the blend, "
                 "at least 1 mm)" ) },
            { &FIELD_SHAPE::m_approach, -2.0, false, true, _( "Approach" ),
              _( "The fan's straight into each pad" ) },
            { &FIELD_SHAPE::m_fan, -1.0, false, true, _( "Fan length" ),
              _( "The band ends this far before its part's first row of pads, room for the fan "
                 "(empty: from how far the pads spread across the band)" ) } };

        wxFlexGridSizer* grid = new wxFlexGridSizer( 2, gap, gap );
        grid->AddGrowableCol( 1 );

        for( const ROW& row : rows )
        {
            SHAPE_LENGTH len;
            len.m_member = row.member;
            len.m_auto = row.autoValue;
            len.m_hub = row.hub;
            len.m_band = row.band;
            len.m_label = new wxStaticText( m_scroll, wxID_ANY, row.name );
            len.m_text = new wxTextCtrl( m_scroll, wxID_ANY, wxEmptyString, wxDefaultPosition,
                                         wxDefaultSize, wxTE_PROCESS_ENTER );
            len.m_label->SetToolTip( row.tip );
            len.m_text->SetToolTip( row.tip );
            grid->Add( len.m_label, 0, wxALIGN_CENTER_VERTICAL );
            grid->Add( len.m_text, 1, wxEXPAND );

            auto sent = [this]()
                        {
                            if( !m_syncing && m_events.m_shapeChanged )
                                m_events.m_shapeChanged();
                        };

            len.m_text->Bind( wxEVT_TEXT_ENTER, [sent]( wxCommandEvent& ) { sent(); } );
            len.m_text->Bind( wxEVT_KILL_FOCUS,
                              [sent]( wxFocusEvent& aEvent )
                              {
                                  sent();
                                  aEvent.Skip();
                              } );

            m_shapeLengths.push_back( len );
        }

        // Its strength (hubs and strokes): a number, not a length
        {
            const wxString tip = _( "How strongly this shape holds the field: a point belongs to "
                                    "the shape with the least distance divided by strength.  A "
                                    "weaker hub (0.5, 0.25) beside a stronger one owns a well "
                                    "the stronger one's lanes wrap round.  Empty: 1." );

            m_strengthLabel = new wxStaticText( m_scroll, wxID_ANY, _( "Strength" ) );
            m_strength = new wxTextCtrl( m_scroll, wxID_ANY, wxEmptyString, wxDefaultPosition,
                                         wxDefaultSize, wxTE_PROCESS_ENTER );
            m_strength->SetHint( wxS( "1" ) );
            m_strengthLabel->SetToolTip( tip );
            m_strength->SetToolTip( tip );
            grid->Add( m_strengthLabel, 0, wxALIGN_CENTER_VERTICAL );
            grid->Add( m_strength, 1, wxEXPAND );

            auto sent = [this]()
                        {
                            if( !m_syncing && m_events.m_shapeChanged )
                                m_events.m_shapeChanged();
                        };

            m_strength->Bind( wxEVT_TEXT_ENTER, [sent]( wxCommandEvent& ) { sent(); } );
            m_strength->Bind( wxEVT_KILL_FOCUS,
                              [sent]( wxFocusEvent& aEvent )
                              {
                                  sent();
                                  aEvent.Skip();
                              } );
        }

        col->Add( grid, 0, wxEXPAND | wxALL, gap * 2 );
    }

    // The meters
    heading( _( "Meters" ) );
    m_status = new wxStaticText( m_scroll, wxID_ANY, wxEmptyString );
    col->Add( m_status, 0, wxEXPAND | wxLEFT | wxRIGHT, gap * 2 );
    m_meters = new wxStaticText( m_scroll, wxID_ANY, wxEmptyString );
    col->Add( m_meters, 0, wxEXPAND | wxLEFT | wxRIGHT | wxTOP, gap * 2 );

    col->Add( new wxStaticText( m_scroll, wxID_ANY, _( "Problems (click to zoom):" ) ), 0,
              wxLEFT | wxRIGHT | wxTOP, gap * 2 );
    m_left = new wxListBox( m_scroll, wxID_ANY, wxDefaultPosition,
                            wxSize( -1, FromDIP( 140 ) ), 0, nullptr, wxLB_HSCROLL );
    col->Add( m_left, 0, wxEXPAND | wxLEFT | wxRIGHT, gap * 2 );

    m_left->Bind( wxEVT_LISTBOX,
                  [this]( wxCommandEvent& aEvent )
                  {
                      const int k = aEvent.GetSelection();

                      if( k >= 0 && k < (int) m_leftBoxes.size() && m_events.m_zoomTo )
                          m_events.m_zoomTo( m_leftBoxes[k] );
                  } );

    // Layer roles
    heading( _( "Layers" ) );

    wxFlexGridSizer* grid = new wxFlexGridSizer( 2, gap, gap );
    grid->AddGrowableCol( 1 );

    // The stack first: it sets the roles' defaults
    {
        const wxString tip = _( "Lanes on In2, rails routed: lanes on the second inner layer, hops "
                                "on the back, every rail routed as tracks.\n"
                                "Power plane on In2: hops share the parts' layer, lanes on the "
                                "back, and one rail (the plane net) gets the second inner layer as "
                                "a plane: a via to it from each of its pads.  Route adds the "
                                "plane's zone when the board has none.\n"
                                "Default: the power plane when an inner layer already holds a "
                                "zone of a net other than ground (that layer and net), else lanes "
                                "on In2." );
        wxStaticText* label = new wxStaticText( m_scroll, wxID_ANY, _( "Stack" ) );

        m_stack = new wxChoice( m_scroll, wxID_ANY );
        m_stack->Append( _( "Default" ) );
        m_stack->Append( _( "Lanes on In2, rails routed" ) );
        m_stack->Append( _( "Power plane on In2" ) );
        m_stack->SetSelection( 0 );
        label->SetToolTip( tip );
        m_stack->SetToolTip( tip );
        grid->Add( label, 0, wxALIGN_CENTER_VERTICAL );
        grid->Add( m_stack, 1, wxEXPAND );
        m_stack->Bind( wxEVT_CHOICE,
                       [this]( wxCommandEvent& )
                       {
                           changed();
                           giveBackFocus();
                       } );

        const wxString netTip = _( "The power plane's rail.  Empty: the net of the zone already on "
                                   "the plane's layer, else the rail with the most pads." );
        wxStaticText* netLabel = new wxStaticText( m_scroll, wxID_ANY, _( "Plane net" ) );

        m_powerNet = new wxTextCtrl( m_scroll, wxID_ANY, wxEmptyString, wxDefaultPosition,
                                     wxDefaultSize, wxTE_PROCESS_ENTER );
        m_powerNet->SetHint( _( "most pads" ) );
        netLabel->SetToolTip( netTip );
        m_powerNet->SetToolTip( netTip );
        grid->Add( netLabel, 0, wxALIGN_CENTER_VERTICAL );
        grid->Add( m_powerNet, 1, wxEXPAND );
        m_powerNet->Bind( wxEVT_TEXT_ENTER, [this]( wxCommandEvent& ) { changed(); } );
        m_powerNet->Bind( wxEVT_KILL_FOCUS,
                          [this]( wxFocusEvent& aEvent )
                          {
                              changed();
                              aEvent.Skip();
                          } );

        // The rails pinned either way in the planning phase (the power stack): a region of the
        // power layer, or tracks
        auto pinBox = [&]( wxTextCtrl*& aBox, const wxString& aLabel, const wxString& aHint,
                           const wxString& aTip )
                      {
                          wxStaticText* lbl = new wxStaticText( m_scroll, wxID_ANY, aLabel );

                          aBox = new wxTextCtrl( m_scroll, wxID_ANY, wxEmptyString,
                                                 wxDefaultPosition, wxDefaultSize,
                                                 wxTE_PROCESS_ENTER );
                          aBox->SetHint( aHint );
                          lbl->SetToolTip( aTip );
                          aBox->SetToolTip( aTip );
                          grid->Add( lbl, 0, wxALIGN_CENTER_VERTICAL );
                          grid->Add( aBox, 1, wxEXPAND );
                          aBox->Bind( wxEVT_TEXT_ENTER, [this]( wxCommandEvent& ) { changed(); } );
                          aBox->Bind( wxEVT_KILL_FOCUS,
                                      [this]( wxFocusEvent& aEvent )
                                      {
                                          changed();
                                          aEvent.Skip();
                                      } );
                      };

        pinBox( m_planeNets, _( "Region nets" ), _( "wide rails, 8+ pads" ),
                _( "Rails given a region of the power layer of their own (power plane stack), "
                   "space or comma separated.  Empty: the planner's rule (rails at least four "
                   "lane pitches wide, and rails with 8 or more pads)." ) );
        pinBox( m_trackNets, _( "Track nets" ), _( "none" ),
                _( "Rails routed as tracks, never a region of the power layer (power plane "
                   "stack), space or comma separated." ) );

        // How far each region grows past its corridors and vias into the free power layer (a
        // length in the frame's units), or Fill: as far as it reaches
        const wxString growTip = _( "How far each region of the power layer grows past its "
                                    "corridors and vias into the free layer (power plane stack); "
                                    "regions grow together, a clearance apart.  Fill: each grows "
                                    "as far as it reaches.  Default 3 mm." );
        wxStaticText* growLabel = new wxStaticText( m_scroll, wxID_ANY, _( "Region growth" ) );
        wxBoxSizer*   growRow = new wxBoxSizer( wxHORIZONTAL );
        wxStaticText* growUnits = new wxStaticText( m_scroll, wxID_ANY, wxEmptyString );

        m_planeGrow = new wxTextCtrl( m_scroll, wxID_ANY, wxEmptyString, wxDefaultPosition,
                                      wxDefaultSize, wxTE_PROCESS_ENTER );
        m_planeGrowBinder = std::make_unique<UNIT_BINDER>( m_frame, growLabel, m_planeGrow,
                                                           growUnits, true, false );
        m_planeFill = new wxCheckBox( m_scroll, wxID_ANY, _( "Fill" ) );

        for( wxWindow* w : std::initializer_list<wxWindow*>{ growLabel, m_planeGrow, m_planeFill } )
            w->SetToolTip( growTip );

        growRow->Add( m_planeGrow, 1, wxEXPAND );
        growRow->Add( growUnits, 0, wxALIGN_CENTER_VERTICAL | wxLEFT, gap );
        growRow->Add( m_planeFill, 0, wxALIGN_CENTER_VERTICAL | wxLEFT, gap * 2 );
        grid->Add( growLabel, 0, wxALIGN_CENTER_VERTICAL );
        grid->Add( growRow, 1, wxEXPAND );

        m_planeGrow->Bind( wxEVT_TEXT_ENTER, [this]( wxCommandEvent& ) { changed(); } );
        m_planeGrow->Bind( wxEVT_KILL_FOCUS,
                           [this]( wxFocusEvent& aEvent )
                           {
                               changed();
                               aEvent.Skip();
                           } );
        m_planeFill->Bind( wxEVT_CHECKBOX,
                           [this]( wxCommandEvent& )
                           {
                               m_planeGrow->Enable( !m_planeFill->GetValue() );
                               changed();
                               giveBackFocus();
                           } );

        // The rest of the power layer's pour settings, each a length in the frame's units
        struct PLANE_ROW
        {
            double FIELD_SETTINGS::* member;
            wxString                 name;
            wxString                 tip;
        };

        const PLANE_ROW planeRows[] = {
            { &FIELD_SETTINGS::m_planeNeck, _( "Region neck" ),
              _( "A region's least width where its corridors pass through-hole pads and holes "
                 "(power plane stack).  Default 0.3 mm." ) },
            { &FIELD_SETTINGS::m_planeMinWidth, _( "Pour min width" ),
              _( "The power layer's zones' least width (their minimum thickness); the planner "
                 "checks each plane by filling it with this, as KiCad will.  Default 0.2 mm." ) },
            { &FIELD_SETTINGS::m_planeBackgroundWidth, _( "Background paths" ),
              _( "The power layer's background keeps paths this wide (or its rail's width, if "
                 "wider) to every via of its; no region pours over them, so the background stays "
                 "one piece.  Default 1 mm." ) },
            { &FIELD_SETTINGS::m_planeBridge, _( "Least bridge" ),
              _( "The narrowest copper a plane of the power layer joins through where room is "
                 "short (a margin over Pour min width).  Default 0.4 mm." ) },
            { &FIELD_SETTINGS::m_planeSliver, _( "Sliver to region" ),
              _( "Background narrower than this beside a region, and background none of its "
                 "vias reaches, is given to the region: the background is wide or not there.  "
                 "Default 1 mm." ) },
            { &FIELD_SETTINGS::m_planeClose, _( "Close bays" ),
              _( "A region's inward bays up to this radius are filled, so pours are compact, "
                 "not snakes.  0: off.  Default 4 mm." ) },
            { &FIELD_SETTINGS::m_planeAntipadGap, _( "Via antipad gap" ),
              _( "The router keeps two vias' antipads (or a via's and a through-hole pad's) on "
                 "the power layer at least this far apart, out of the band where KiCad's fill "
                 "would leave a neck (0.22 mm does).  0: off; the planner plugs such a gap "
                 "with a hole instead, and no net is lost to moved vias.  Default 0." ) } };

        for( const PLANE_ROW& row : planeRows )
        {
            LENGTH len;
            len.m_member = row.member;

            wxStaticText* label = new wxStaticText( m_scroll, wxID_ANY, row.name );
            wxBoxSizer*   line = new wxBoxSizer( wxHORIZONTAL );
            wxStaticText* units = new wxStaticText( m_scroll, wxID_ANY, wxEmptyString );

            len.m_text = new wxTextCtrl( m_scroll, wxID_ANY, wxEmptyString, wxDefaultPosition,
                                         wxDefaultSize, wxTE_PROCESS_ENTER );
            len.m_binder = std::make_unique<UNIT_BINDER>( m_frame, label, len.m_text, units,
                                                          true, false );
            label->SetToolTip( row.tip );
            len.m_text->SetToolTip( row.tip );

            line->Add( len.m_text, 1, wxEXPAND );
            line->Add( units, 0, wxALIGN_CENTER_VERTICAL | wxLEFT, gap );
            grid->Add( label, 0, wxALIGN_CENTER_VERTICAL );
            grid->Add( line, 1, wxEXPAND );

            len.m_text->Bind( wxEVT_TEXT_ENTER, [this]( wxCommandEvent& ) { changed(); } );
            len.m_text->Bind( wxEVT_KILL_FOCUS,
                              [this]( wxFocusEvent& aEvent )
                              {
                                  changed();
                                  aEvent.Skip();
                              } );

            m_planeLengths.push_back( std::move( len ) );
        }
    }

    const wxString roles[4] = { _( "Parts" ), _( "Lanes" ), _( "Hops" ), _( "Ground plane" ) };

    for( int k : { FIELD_FRONT, FIELD_GROUND, FIELD_LANE, FIELD_HOP } )
    {
        grid->Add( new wxStaticText( m_scroll, wxID_ANY, roles[k] ), 0, wxALIGN_CENTER_VERTICAL );
        m_layer[k] = new wxChoice( m_scroll, wxID_ANY );
        grid->Add( m_layer[k], 1, wxEXPAND );
        m_layer[k]->Bind( wxEVT_CHOICE,
                          [this]( wxCommandEvent& )
                          {
                              changed();
                              giveBackFocus();
                          } );
    }

    col->Add( grid, 0, wxEXPAND | wxALL, gap * 2 );

    m_stackWhy = new wxStaticText( m_scroll, wxID_ANY, wxEmptyString );
    col->Add( m_stackWhy, 0, wxEXPAND | wxLEFT | wxRIGHT, gap * 2 );

    // Spacing
    heading( _( "Spacing (0: from the rules)" ) );

    struct ROW
    {
        double FIELD_SETTINGS::* member;
        wxString                 name;
        wxString                 tip;
    };

    const ROW rows[] = {
        { &FIELD_SETTINGS::m_pitch, _( "Pitch" ), _( "Lanes and hops centre to centre; 0 is "
                                                     "track width plus clearance" ) },
        { &FIELD_SETTINGS::m_track, _( "Track" ), _( "Signal track width; 0 is the Default net "
                                                     "class's" ) },
        { &FIELD_SETTINGS::m_clearance, _( "Clearance" ), _( "0 is the Default net class's; "
                                                             "a class with a larger clearance "
                                                             "keeps its own for its nets" ) },
        { &FIELD_SETTINGS::m_via, _( "Via" ), _( "Via diameter; 0 is the Default net "
                                                 "class's" ) },
        { &FIELD_SETTINGS::m_drill, _( "Drill" ), _( "Via drill; 0 is the Default net "
                                                     "class's" ) },
        { &FIELD_SETTINGS::m_minRadius, _( "Least radius" ), _( "The least radius the copper "
                                                                "turns on" ) },
        { &FIELD_SETTINGS::m_hubRadius, _( "Hub radius" ), _( "A hub's reference radius: "
                                                              "where its hops are a pitch "
                                                              "apart" ) },
        { &FIELD_SETTINGS::m_bendRadius, _( "Bend radius" ), _( "A bent stroke: 0 runs smooth "
                                                                "through its points; else its "
                                                                "corners are rounded at this "
                                                                "radius" ) } };

    wxFlexGridSizer* lengths = new wxFlexGridSizer( 4, gap, gap );
    lengths->AddGrowableCol( 1 );

    for( const ROW& row : rows )
    {
        LENGTH len;
        len.m_member = row.member;

        wxStaticText* label = new wxStaticText( m_scroll, wxID_ANY, row.name );
        len.m_text = new wxTextCtrl( m_scroll, wxID_ANY, wxEmptyString, wxDefaultPosition,
                                     wxDefaultSize, wxTE_PROCESS_ENTER );
        wxStaticText* units = new wxStaticText( m_scroll, wxID_ANY, wxEmptyString );
        len.m_hint = new wxStaticText( m_scroll, wxID_ANY, wxEmptyString );
        len.m_binder = std::make_unique<UNIT_BINDER>( m_frame, label, len.m_text, units, true,
                                                      false );

        label->SetToolTip( row.tip );
        len.m_text->SetToolTip( row.tip );

        lengths->Add( label, 0, wxALIGN_CENTER_VERTICAL );
        lengths->Add( len.m_text, 1, wxEXPAND );
        lengths->Add( units, 0, wxALIGN_CENTER_VERTICAL );
        lengths->Add( len.m_hint, 0, wxALIGN_CENTER_VERTICAL );

        len.m_text->Bind( wxEVT_TEXT_ENTER, [this]( wxCommandEvent& ) { changed(); } );
        len.m_text->Bind( wxEVT_KILL_FOCUS,
                          [this]( wxFocusEvent& aEvent )
                          {
                              changed();
                              aEvent.Skip();
                          } );

        m_lengths.push_back( std::move( len ) );
    }

    col->Add( lengths, 0, wxEXPAND | wxALL, gap * 2 );

    // Nets
    heading( _( "Nets" ) );

    auto textRow = [&]( const wxString& aLabel, const wxString& aTip, long aStyle )
                   {
                       col->Add( new wxStaticText( m_scroll, wxID_ANY, aLabel ), 0,
                                 wxLEFT | wxRIGHT | wxTOP, gap * 2 );
                       wxTextCtrl* t = new wxTextCtrl( m_scroll, wxID_ANY, wxEmptyString,
                                                       wxDefaultPosition,
                                                       wxSize( -1, aStyle & wxTE_MULTILINE
                                                                           ? FromDIP( 70 )
                                                                           : -1 ),
                                                       aStyle );
                       t->SetToolTip( aTip );
                       col->Add( t, 0, wxEXPAND | wxLEFT | wxRIGHT, gap * 2 );
                       t->Bind( wxEVT_KILL_FOCUS,
                                [this]( wxFocusEvent& aEvent )
                                {
                                    changed();
                                    aEvent.Skip();
                                } );

                       if( !( aStyle & wxTE_MULTILINE ) )
                           t->Bind( wxEVT_TEXT_ENTER, [this]( wxCommandEvent& ) { changed(); } );

                       return t;
                   };

    m_markedNets = textRow( _( "Marked nets (stay on the parts layer, routed first):" ),
                            _( "Net names, wildcards allowed (USB_*), separated by spaces or "
                               "commas" ),
                            wxTE_PROCESS_ENTER );
    m_markedClasses = textRow( _( "Marked net classes:" ),
                               _( "Net class names, separated by spaces or commas" ),
                               wxTE_PROCESS_ENTER );
    m_rails = textRow( _( "Rail widths (one per line: NET width):" ),
                       _( "A net here is a rail at this width, in the frame's units.  Nets "
                          "whose class is wider than Default are rails at their class's "
                          "width without being named here." ),
                       wxTE_MULTILINE );

    // Parts
    heading( _( "Parts" ) );

    m_moveParts = new wxCheckBox( m_scroll, wxID_ANY, _( "Move parts" ) );
    m_moveParts->SetToolTip( _( "When a net would be left out, the planner may move a small "
                                "part near it (3 or fewer surface pads, not locked) 0.5 to 2 mm "
                                "along the board's axes.  Route moves the part with the copper; "
                                "one undo puts both back.  The pane lists each move and why." ) );
    m_moveParts->Bind( wxEVT_CHECKBOX, [this]( wxCommandEvent& ) { changed(); } );
    col->Add( m_moveParts, 0, wxLEFT | wxRIGHT | wxTOP, gap * 2 );

    m_keepBackClear = new wxCheckBox( m_scroll, wxID_ANY, _( "Keep back parts clear" ) );
    m_keepBackClear->SetToolTip( _( "Parts on the back: no other net's copper on the back layer "
                                    "under their courtyards, and no via there.  Costly on a "
                                    "board with many back parts; off by default." ) );
    m_keepBackClear->Bind( wxEVT_CHECKBOX, [this]( wxCommandEvent& ) { changed(); } );
    col->Add( m_keepBackClear, 0, wxLEFT | wxRIGHT | wxTOP, gap * 2 );

    // Planning
    heading( _( "Planning" ) );

    m_budget = textRow( _( "Budget (seconds; 0: none):" ),
                        _( "A full plan stops at this many seconds with the best plan so far; "
                           "the stages it did not run are listed.  60 by default." ),
                        wxTE_PROCESS_ENTER );

    m_scroll->SetSizer( col );
    m_scroll->FitInside();

    outer->Add( m_scroll, 1, wxEXPAND );
    SetSizer( outer );

    Bind( wxEVT_CHAR_HOOK, &FIELD_PANEL::onCharHook, this );

    blendLabel();
    ShowShape( nullptr, wxEmptyString );
}


void FIELD_PANEL::onCharHook( wxKeyEvent& aEvent )
{
    wxWindow*  focus = wxWindow::FindFocus();
    const bool typing = focus && dynamic_cast<wxTextEntry*>( focus );

    if( typing )
    {
        // Esc leaves the number as it is and gives the keys back; everything else is typing
        if( aEvent.GetKeyCode() == WXK_ESCAPE )
        {
            giveBackFocus();
            return;
        }

        aEvent.Skip();
        return;
    }

    // Any other key is the board's: hotkeys keep working while the pane has the focus (and
    // while it floats, when key events do not reach the canvas on their own on macOS)
    if( !m_frame || !m_frame->GetCanvas() )
    {
        aEvent.Skip();
        return;
    }

    aEvent.SetEventType( wxEVT_CHAR );
    m_frame->GetCanvas()->OnEvent( aEvent );
    giveBackFocus();
}


void FIELD_PANEL::blendLabel()
{
    if( !m_blendValue )
        return;

    const double mm = m_blend->GetValue() * BLEND_STEP;

    m_blendValue->SetLabel( mm <= 0 ? wxString( _( "crisp" ) )
                                    : m_frame->StringFromValue( pcbIUScale.mmToIU( mm ), true ) );
}


void FIELD_PANEL::ShowBlend( double aMm )
{
    m_syncing = true;
    m_blend->SetValue( KiROUND( std::clamp( aMm, 0.0, BLEND_MAX ) / BLEND_STEP ) );
    blendLabel();
    m_syncing = false;
}


void FIELD_PANEL::ShowShape( const FIELD_SHAPE* aShape, const wxString& aDescription )
{
    m_syncing = true;
    m_shapeShown = aShape != nullptr;

    m_shapeLabel->SetLabel( aShape ? aDescription : wxString( _( "None selected: click one." ) ) );
    m_shapeLabel->Wrap( std::max( 100, m_scroll->GetClientSize().x - FromDIP( 16 ) ) );

    const bool stroke = aShape && !aShape->IsHub();

    m_roundStart->Show( stroke );
    m_roundEnd->Show( stroke );
    m_band->Show( stroke );

    if( stroke )
    {
        m_roundStart->SetValue( aShape->IsTail() || aShape->m_roundStart );
        m_roundStart->Enable( !aShape->IsTail() );
        m_roundEnd->SetValue( aShape->m_roundEnd );

        // The band's nets by name (a peeled net marked)
        wxString band;

        if( aShape->IsBand() )
        {
            band = wxString::Format( _( "Band (J), %d nets:" ), (int) aShape->m_bandNets.size() );

            for( const wxString& net : aShape->m_bandNets )
            {
                band += wxS( " " ) + net;

                if( aShape->IsPeeled( net ) )
                    band += _( " (peels)" );
            }
        }
        else
        {
            band = aShape->CanBand() ? _( "No band (J)." ) : _( "No band: a tail can have one." );
        }

        m_band->SetLabel( band );
        m_band->Wrap( std::max( 100, m_scroll->GetClientSize().x - FromDIP( 16 ) ) );
    }

    for( SHAPE_LENGTH& len : m_shapeLengths )
    {
        const bool show = aShape && ( aShape->IsHub() ? len.m_hub
                                                      : !len.m_hub
                                                                && ( !len.m_band
                                                                     || aShape->IsBand() ) );

        len.m_label->Show( show );
        len.m_text->Show( show );

        if( !show )
            continue;

        const double v = aShape->*( len.m_member );

        // The planner's choice shows as nothing
        len.m_text->ChangeValue( v == len.m_auto || v < 0
                                         ? wxString()
                                         : m_frame->StringFromValue( pcbIUScale.mmToIU( v ),
                                                                     false ) );
    }

    m_strengthLabel->Show( aShape != nullptr );
    m_strength->Show( aShape != nullptr );

    if( aShape )
    {
        m_strength->ChangeValue( aShape->m_strength == 1.0
                                         ? wxString()
                                         : wxString::FromCDouble( aShape->m_strength ) );
    }

    m_scroll->FitInside();
    Layout();
    m_syncing = false;
}


void FIELD_PANEL::ReadShape( FIELD_SHAPE& aShape ) const
{
    if( !m_shapeShown )
        return;

    if( !aShape.IsHub() )
    {
        if( !aShape.IsTail() )
            aShape.m_roundStart = m_roundStart->GetValue();

        aShape.m_roundEnd = m_roundEnd->GetValue();
    }

    const FIELD_SHAPE dflt;

    for( const SHAPE_LENGTH& len : m_shapeLengths )
    {
        if( !len.m_text->IsShown() )
            continue;

        const wxString text = len.m_text->GetValue().Trim().Trim( false );

        if( text.IsEmpty() )
        {
            aShape.*( len.m_member ) = dflt.*( len.m_member );
            continue;
        }

        aShape.*( len.m_member ) = std::max( 0.0,
                                             pcbIUScale.IUTomm( m_frame->ValueFromString( text ) ) );
    }

    // The strength: empty or not a number is 1; kept between 0.05 and 10
    double strength = 1.0;
    wxString text = m_strength->GetValue().Trim().Trim( false );

    text.Replace( wxS( "," ), wxS( "." ) );

    if( text.IsEmpty() || !text.ToCDouble( &strength ) || !( strength > 0 ) )
        strength = 1.0;

    aShape.m_strength = std::clamp( strength, 0.05, 10.0 );
}


void FIELD_PANEL::giveBackFocus()
{
    if( m_frame && m_frame->GetCanvas() )
        m_frame->GetCanvas()->SetFocus();
}


void FIELD_PANEL::changed()
{
    if( !m_syncing && m_events.m_settingsChanged )
        m_events.m_settingsChanged();
}


void FIELD_PANEL::ShowSettings( const FIELD_SETTINGS& aSettings, const BOARD* aBoard, int aTool )
{
    m_syncing = true;

    m_tool->SetSelection( aTool );

    // The stack, and what it comes to on this board
    m_stack->SetSelection( aSettings.m_stack == FIELD_STACK_LANES   ? 1
                           : aSettings.m_stack == FIELD_STACK_POWER ? 2
                                                                    : 0 );
    m_powerNet->ChangeValue( aSettings.m_powerNet );
    m_planeNets->ChangeValue( aSettings.m_planeNets );
    m_trackNets->ChangeValue( aSettings.m_trackNets );

    // A region's growth: below 0 is Fill (the box keeps the default length, greyed)
    {
        const bool fill = aSettings.m_planeGrow < 0;

        m_planeFill->SetValue( fill );
        m_planeGrow->Enable( !fill );
        m_planeGrowBinder->SetValue(
                pcbIUScale.mmToIU( fill ? FIELD_SETTINGS().m_planeGrow : aSettings.m_planeGrow ) );
    }

    for( LENGTH& len : m_planeLengths )
        len.m_binder->SetValue( pcbIUScale.mmToIU( aSettings.*( len.m_member ) ) );

    {
        const FIELD_LAYERS now = FieldLayers( aBoard, aSettings );
        FIELD_SETTINGS     byDefault;

        byDefault.m_powerNet = aSettings.m_powerNet;

        const FIELD_LAYERS dflt = FieldLayers( aBoard, byDefault );

        m_stack->SetString( 0, wxString::Format( _( "Default (%s)" ),
                                                 dflt.m_powerStack ? _( "power plane" )
                                                                   : _( "lanes on In2" ) ) );
        m_stackWhy->SetLabel( now.Ok() ? now.m_stackWhy : now.m_problem );
        m_stackWhy->Wrap( std::max( 100, m_scroll->GetClientSize().x - FromDIP( 16 ) ) );
    }

    // The layers: the default first (on the stack chosen), then every copper layer
    FIELD_SETTINGS stackOnly;

    stackOnly.m_stack = aSettings.m_stack;
    stackOnly.m_powerNet = aSettings.m_powerNet;

    const FIELD_LAYERS deflt = FieldLayers( aBoard, stackOnly );
    const wxString     names[4] = { aSettings.m_front, aSettings.m_lane, aSettings.m_hop,
                                    aSettings.m_ground };

    m_layerIds.clear();

    if( aBoard )
    {
        for( PCB_LAYER_ID layer : aBoard->GetEnabledLayers().CuStack() )
            m_layerIds.push_back( layer );
    }

    for( int k = 0; k < 4; k++ )
    {
        m_layer[k]->Clear();

        wxString dflt = aBoard && deflt.m_layer[k] != UNDEFINED_LAYER
                                ? aBoard->GetLayerName( deflt.m_layer[k] )
                                : wxString( _( "none" ) );

        m_layer[k]->Append( wxString::Format( _( "Default (%s)" ), dflt ) );

        int sel = 0;

        for( size_t i = 0; i < m_layerIds.size(); i++ )
        {
            const wxString name = aBoard->GetLayerName( m_layerIds[i] );
            m_layer[k]->Append( name );

            if( !names[k].IsEmpty() && name == names[k] )
                sel = (int) i + 1;
        }

        m_layer[k]->SetSelection( sel );
    }

    for( LENGTH& len : m_lengths )
        len.m_binder->SetValue( pcbIUScale.mmToIU( aSettings.*( len.m_member ) ) );

    m_markedNets->ChangeValue( aSettings.m_markedNets );
    m_markedClasses->ChangeValue( aSettings.m_markedClasses );
    m_moveParts->SetValue( aSettings.m_moveParts );
    m_keepBackClear->SetValue( aSettings.m_keepBackClear );
    m_budget->ChangeValue( wxString::Format( wxS( "%g" ), aSettings.m_budget ) );

    wxString rails;

    for( const auto& [net, width] : aSettings.m_railWidths )
    {
        rails += net + wxS( " " )
                 + m_frame->StringFromValue( pcbIUScale.mmToIU( width ), false ) + wxS( "\n" );
    }

    m_rails->ChangeValue( rails );

    m_syncing = false;
}


FIELD_SETTINGS FIELD_PANEL::ReadSettings( const FIELD_SETTINGS& aBase ) const
{
    FIELD_SETTINGS st = aBase;
    wxString*      names[4] = { &st.m_front, &st.m_lane, &st.m_hop, &st.m_ground };

    for( int k = 0; k < 4; k++ )
    {
        const int sel = m_layer[k]->GetSelection();

        *names[k] = sel <= 0 || sel > (int) m_layerIds.size() ? wxString()
                                                              : m_layer[k]->GetString( sel );
    }

    for( const LENGTH& len : m_lengths )
        st.*( len.m_member ) = std::max( 0.0, pcbIUScale.IUTomm( len.m_binder->GetDoubleValue() ) );

    st.m_markedNets = m_markedNets->GetValue();
    st.m_markedClasses = m_markedClasses->GetValue();
    st.m_moveParts = m_moveParts->GetValue();
    st.m_keepBackClear = m_keepBackClear->GetValue();

    double budget = 0.0;

    if( m_budget->GetValue().Trim().Trim( false ).ToCDouble( &budget ) && budget >= 0.0 )
        st.m_budget = budget;
    st.m_stack = m_stack->GetSelection() == 1   ? wxString( FIELD_STACK_LANES )
                 : m_stack->GetSelection() == 2 ? wxString( FIELD_STACK_POWER )
                                                : wxString();
    st.m_powerNet = m_powerNet->GetValue().Trim().Trim( false );
    st.m_planeNets = m_planeNets->GetValue().Trim().Trim( false );
    st.m_trackNets = m_trackNets->GetValue().Trim().Trim( false );

    // Fill, or a negative length, is "as far as it reaches"
    {
        const double grow = pcbIUScale.IUTomm( m_planeGrowBinder->GetDoubleValue() );

        st.m_planeGrow = m_planeFill->GetValue() || grow < 0 ? -1.0 : grow;
    }

    // The rest of the pour lengths: 0 or more (the neck, least width, background paths and
    // bridge at 0 fall back to the planner's least)
    for( const LENGTH& len : m_planeLengths )
        st.*( len.m_member ) = std::max( 0.0, pcbIUScale.IUTomm( len.m_binder->GetDoubleValue() ) );

    st.m_railWidths.clear();

    wxStringTokenizer lines( m_rails->GetValue(), wxS( "\n" ) );

    while( lines.HasMoreTokens() )
    {
        wxString line = lines.GetNextToken().Trim().Trim( false );
        int      space = line.Find( ' ', true );

        if( line.IsEmpty() || space == wxNOT_FOUND )
            continue;

        const wxString net = line.Left( space ).Trim();
        const double   iu = m_frame->ValueFromString( line.Mid( space + 1 ) );

        if( !net.IsEmpty() && iu > 0 )
            st.m_railWidths[net] = pcbIUScale.IUTomm( iu );
    }

    return st;
}


void FIELD_PANEL::ShowMeters( const FIELD_METERS* aMeters, const FIELD_SCENE* aScene,
                              const wxString& aStatus )
{
    m_status->SetLabel( aStatus );

    // The rules' values beside the lengths left at 0
    if( aScene )
    {
        const fp::Rules& r = aScene->m_scene.rules;
        const double     rules[] = { r.track + r.clearance, r.track, r.clearance, r.via, r.drill,
                                     -1, -1, -1 };

        for( size_t k = 0; k < m_lengths.size() && k < std::size( rules ); k++ )
        {
            m_lengths[k].m_hint->SetLabel(
                    rules[k] < 0 ? wxString()
                                 : wxString::Format( _( "uses %s" ),
                                                     m_frame->StringFromValue(
                                                             pcbIUScale.mmToIU( rules[k] ),
                                                             true ) ) );
        }
    }

    wxString text;

    if( aScene )
    {
        text += wxString::Format( _( "%d signal nets, %d rails, ground %s\n" ),
                                  (int) aScene->m_signals.size(), (int) aScene->m_rails.size(),
                                  aScene->m_ground.IsEmpty() ? wxString( _( "none" ) )
                                                             : aScene->m_ground );

        if( aScene->m_layers.m_powerStack )
        {
            text += wxString::Format( _( "Power plane %s on %s\n" ),
                                      aScene->m_power.IsEmpty() ? wxString( _( "(no rail)" ) )
                                                                : aScene->m_power,
                                      wxString::FromUTF8( aScene->m_scene.power_layer ) );
        }

        for( const wxString& note : aScene->m_notes )
            text += wxS( "- " ) + note + wxS( "\n" );
    }

    m_left->Clear();
    m_leftBoxes.clear();

    if( aMeters )
    {
        text += wxString::Format( _( "Connections: %d of %d\n" ), aMeters->m_connections,
                                  aMeters->m_needed );
        text += wxString::Format( _( "Lanes at the busiest cut: %d used, room for %d\n" ),
                                  aMeters->m_lanesUsed, aMeters->m_lanesRoom );
        text += wxString::Format( _( "Hops at the busiest cut: %d used, room for %d\n" ),
                                  aMeters->m_hopsUsed, aMeters->m_hopsRoom );
        text += wxString::Format( _( "%d tracks, %d vias; planned in %.2f s%s\n" ),
                                  aMeters->m_tracks, aMeters->m_vias, aMeters->m_seconds,
                                  aMeters->m_warm ? _( " (quick, while dragging)" )
                                                  : wxString() );
        text += wxString::Format( _( "Ground plane %s: %.1f %% cut, longest slot %.1f mm\n" ),
                                  aMeters->m_planeLayer, aMeters->m_planeCutPct,
                                  aMeters->m_planeSlotMm );

        // Each plane's pads that reach it (the ground, and the power plane on its stack)
        // A plane of the power layer the planner's self-check filled as KiCad will: in one
        // piece, or (a problem) in several
        auto pieces = []( const FIELD_METERS::PLANE& aPlane ) -> wxString
                      {
                          if( aPlane.m_pieces <= 0 )
                              return wxString();

                          if( aPlane.m_pieces == 1 )
                              return _( ", one piece" );

                          return wxString::Format( _( ", IN %d PIECES (KiCad will find %d "
                                                      "unconnected)" ),
                                                   aPlane.m_pieces, aPlane.m_pieces - 1 );
                      };

        auto narrowest = []( const std::vector<std::pair<VECTOR2D, double>>& aList ) -> double
                         {
                             double least = aList[0].second;

                             for( const auto& [at, w] : aList )
                                 least = std::min( least, w );

                             return least;
                         };

        // Its necks (the self-check: copper under the board's minimum connection width joining
        // two wider parts, which KiCad's DRC warns of) and, beside them, its thin places (from
        // that minimum up to the zone's least width: KiCad passes them, a note): how many, the
        // narrowest
        auto necks = [&]( const FIELD_METERS::PLANE& aPlane ) -> wxString
                     {
                         wxString words;

                         if( !aPlane.m_necks.empty() )
                         {
                             words += wxString::Format( aPlane.m_necks.size() == 1
                                                          ? _( ", %d NECK (%.3f mm, KiCad will "
                                                               "warn: connection width)" )
                                                          : _( ", %d NECKS (narrowest %.3f mm, "
                                                               "KiCad will warn: connection "
                                                               "width)" ),
                                                        (int) aPlane.m_necks.size(),
                                                        narrowest( aPlane.m_necks ) );
                         }

                         if( !aPlane.m_thin.empty() )
                         {
                             words += wxString::Format( aPlane.m_thin.size() == 1
                                                          ? _( ", %d thin (%.3f mm, KiCad "
                                                               "passes)" )
                                                          : _( ", %d thin (narrowest %.3f mm, "
                                                               "KiCad passes)" ),
                                                        (int) aPlane.m_thin.size(),
                                                        narrowest( aPlane.m_thin ) );
                         }

                         return words;
                     };

        for( const FIELD_METERS::PLANE& pl : aMeters->m_planes )
        {
            if( pl.m_region )
            {
                text += wxString::Format( _( "Region %s on %s: %d of %d pads joined, %.0f mm2 "
                                             "in %d outlines%s%s\n" ),
                                          pl.m_net, pl.m_layer, pl.m_pads - pl.m_unjoined,
                                          pl.m_pads, pl.m_area, pl.m_outlines, pieces( pl ),
                                          necks( pl ) );

                if( !pl.m_note.IsEmpty() )
                    text += wxS( "    " ) + pl.m_note + wxS( "\n" );

                continue;
            }

            text += wxString::Format( _( "%s %s on %s: %d of %d pads joined%s%s\n" ),
                                      pl.m_power ? _( "Power plane" ) : _( "Ground" ), pl.m_net,
                                      pl.m_layer, pl.m_pads - pl.m_unjoined, pl.m_pads,
                                      pieces( pl ), necks( pl ) );

            if( pl.m_power && pl.m_pieces > 1 && !pl.m_note.IsEmpty() )
                text += wxS( "    " ) + pl.m_note + wxS( "\n" );
        }

        for( const FIELD_METERS::TRACKED& t : aMeters->m_railsAsTracks )
            text += wxString::Format( _( "%s routed as tracks: %s\n" ), t.m_net, t.m_why );

        if( !aMeters->m_wideRails.IsEmpty() )
            text += aMeters->m_wideRails + wxS( "\n" );
        text += wxString::Format( _( "Joins at vias: %d, %d rounded\n" ), aMeters->m_joins,
                                  aMeters->m_joinsRounded );

        if( aMeters->m_copperUnjoined > 0 )
        {
            text += wxString::Format( _( "Self-check: %d planned connections not counted (their "
                                         "copper does not join)\n" ),
                                      aMeters->m_copperUnjoined );
        }

        // The rails at their widths, those laid narrower somewhere, the stages not run
        if( !aMeters->m_rails.empty() )
        {
            wxString rails;

            for( const auto& [net, width] : aMeters->m_rails )
            {
                rails += ( rails.IsEmpty() ? wxString() : wxString( wxS( ", " ) ) ) + net
                         + wxS( " " )
                         + m_frame->StringFromValue( pcbIUScale.mmToIU( width ), true );
            }

            text += wxString::Format( _( "Rails: %s\n" ), rails );
        }

        for( const FIELD_METERS::NECK& nk : aMeters->m_necks )
        {
            text += wxString::Format( _( "%s necks from %s to %s for %s\n" ), nk.m_net,
                                      m_frame->StringFromValue( pcbIUScale.mmToIU( nk.m_width ),
                                                                true ),
                                      m_frame->StringFromValue( pcbIUScale.mmToIU( nk.m_neck ),
                                                                true ),
                                      m_frame->StringFromValue( pcbIUScale.mmToIU( nk.m_length ),
                                                                true ) );
        }

        if( !aMeters->m_skipped.empty() )
        {
            wxString skipped;

            for( const wxString& stage : aMeters->m_skipped )
                skipped += ( skipped.IsEmpty() ? wxString() : wxString( wxS( "; " ) ) ) + stage;

            text += wxString::Format( _( "Not run: %s\n" ), skipped );
        }

        // Parts the plan moves (Route moves them with the copper; one undo puts them back)
        if( !aMeters->m_moves.empty() )
        {
            text += _( "Parts Route moves (a cold plan's; one undo puts them back):\n" );

            for( const FIELD_METERS::MOVED& mv : aMeters->m_moves )
                text += wxS( "- " ) + mv.m_words + wxS( "\n" );
        }

        text += wxString::Format( _( "Pads that cannot get out: %d" ),
                                  (int) aMeters->m_stuckPads.size() );

        for( const FIELD_METERS::MOVED& mv : aMeters->m_moves )
        {
            m_left->Append( mv.m_words );
            m_leftBoxes.push_back( mv.m_to );
        }

        for( const FIELD_METERS::LEFT& l : aMeters->m_stuckPads )
        {
            m_left->Append( wxString::Format( wxS( "%s.%s %s: %s" ), l.m_ref, l.m_pad, l.m_net,
                                              l.m_reason ) );
            m_leftBoxes.push_back( l.m_box );
        }

        for( const FIELD_METERS::LEFT& l : aMeters->m_leftOut )
        {
            m_left->Append( wxString::Format( _( "%s left out (%d): %s" ), l.m_net, l.m_missing,
                                              l.m_reason ) );
            m_leftBoxes.push_back( l.m_box );
        }

        for( const FIELD_METERS::PROBLEM& p : aMeters->m_problems )
        {
            m_left->Append( p.m_count > 1 ? wxString::Format( wxS( "%s (%d): %s" ), p.m_kind,
                                                              p.m_count, p.m_what )
                                          : wxString::Format( wxS( "%s: %s" ), p.m_kind,
                                                              p.m_what ) );
            m_leftBoxes.push_back( p.m_box );
        }

        for( const wxString& band : aMeters->m_bands )
            text += wxS( "\n" ) + band;
    }

    m_meters->SetLabel( text );
    m_meters->Wrap( std::max( 100, m_scroll->GetClientSize().x - FromDIP( 16 ) ) );
    m_scroll->FitInside();
    Layout();
}
