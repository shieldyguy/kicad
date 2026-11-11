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

#include <base_units.h>
#include <board.h>
#include <eda_draw_frame.h>
#include <class_draw_panel_gal.h>
#include <widgets/unit_binder.h>

#include <wx/button.h>
#include <wx/choice.h>
#include <wx/listbox.h>
#include <wx/radiobox.h>
#include <wx/scrolwin.h>
#include <wx/sizer.h>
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
        tools.Add( _( "Hub" ) );
        tools.Add( _( "Pen" ) );
        m_tool = new wxRadioBox( m_scroll, wxID_ANY, _( "Draw" ), wxDefaultPosition,
                                 wxDefaultSize, tools, 2, wxRA_SPECIFY_COLS );
        m_tool->SetToolTip( _( "Hub (H): click a part or empty space.  Pen (P): click points, "
                               "double-click or Enter ends the stroke; an end on a part snaps "
                               "to it.  Drag a handle to move it, Delete removes it." ) );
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

    // The meters
    heading( _( "Meters" ) );
    m_status = new wxStaticText( m_scroll, wxID_ANY, wxEmptyString );
    col->Add( m_status, 0, wxEXPAND | wxLEFT | wxRIGHT, gap * 2 );
    m_meters = new wxStaticText( m_scroll, wxID_ANY, wxEmptyString );
    col->Add( m_meters, 0, wxEXPAND | wxLEFT | wxRIGHT | wxTOP, gap * 2 );

    col->Add( new wxStaticText( m_scroll, wxID_ANY, _( "Left out (click to zoom):" ) ), 0,
              wxLEFT | wxRIGHT | wxTOP, gap * 2 );
    m_left = new wxListBox( m_scroll, wxID_ANY, wxDefaultPosition,
                            wxSize( -1, FromDIP( 90 ) ) );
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
        { &FIELD_SETTINGS::m_clearance, _( "Clearance" ), _( "0 is the largest clearance of "
                                                             "the nets routed" ) },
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

    m_scroll->SetSizer( col );
    m_scroll->FitInside();

    outer->Add( m_scroll, 1, wxEXPAND );
    SetSizer( outer );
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

    // The layers: the default first, then every copper layer
    const FIELD_LAYERS deflt = FieldLayers( aBoard, FIELD_SETTINGS() );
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
        text += wxString::Format( _( "%d tracks, %d vias; planned in %.2f s\n" ),
                                  aMeters->m_tracks, aMeters->m_vias, aMeters->m_seconds );
        text += wxString::Format( _( "Pads that cannot get out: %d" ),
                                  (int) aMeters->m_stuckPads.size() );

        for( const FIELD_METERS::LEFT& l : aMeters->m_stuckPads )
        {
            m_left->Append( wxString::Format( wxS( "%s.%s %s: %s" ), l.m_ref, l.m_pad, l.m_net,
                                              l.m_reason ) );
            m_leftBoxes.push_back( l.m_box );
        }

        for( const FIELD_METERS::LEFT& l : aMeters->m_leftOut )
        {
            m_left->Append( wxString::Format( wxS( "%s (%d): %s" ), l.m_net, l.m_missing,
                                              l.m_reason ) );
            m_leftBoxes.push_back( l.m_box );
        }
    }

    m_meters->SetLabel( text );
    m_meters->Wrap( std::max( 100, m_scroll->GetClientSize().x - FromDIP( 16 ) ) );
    m_scroll->FitInside();
    Layout();
}
