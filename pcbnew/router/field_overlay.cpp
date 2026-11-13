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

#include "field_overlay.h"

#include <gal/graphics_abstraction_layer.h>
#include <gal/painter.h>
#include <view/view.h>

using namespace KIGFX;


FIELD_OVERLAY::FIELD_OVERLAY() :
        EDA_ITEM( nullptr, NOT_USED )   // Never added to a board
{
}


std::vector<int> FIELD_OVERLAY::ViewGetLayers() const
{
    return { LAYER_GP_OVERLAY };
}


const BOX2I FIELD_OVERLAY::ViewBBox() const
{
    BOX2I bbox;
    bbox.SetMaximum();
    return bbox;
}


void FIELD_OVERLAY::ViewDraw( int aLayer, VIEW* aView ) const
{
    GAL*             gal = aView->GetGAL();
    RENDER_SETTINGS* settings = aView->GetPainter()->GetSettings();
    COLOR4D          aux = settings->GetLayerColor( LAYER_AUX_ITEMS );

    if( gal->GetClearColor().Distance( aux ) < 0.5 )
        aux.Invert();

    const COLOR4D magenta( 1.0, 0.0, 1.0, 1.0 );
    const COLOR4D laneColor = settings->GetLayerColor( m_laneLayer );
    const COLOR4D hopColor = settings->GetLayerColor( m_hopLayer );
    const double  px = aView->ToWorld( 1.0 );

    GAL_SCOPED_ATTRS scopedAttrs( *gal, GAL_SCOPED_ATTRS::ALL_ATTRS );
    gal->SetLayerDepth( gal->GetMinDepth() );
    gal->SetIsFill( false );
    gal->SetIsStroke( true );

    // The field: faint families, a pixel wide
    gal->SetLineWidth( 1.0 * px );
    gal->SetStrokeColor( hopColor.WithAlpha( 0.22 ) );

    for( const std::vector<VECTOR2D>& hop : m_hops )
        gal->DrawPolyline( hop );

    gal->SetStrokeColor( laneColor.WithAlpha( 0.30 ) );

    for( const std::vector<VECTOR2D>& lane : m_lanes )
        gal->DrawPolyline( lane );

    // The planned copper, faint (fainter while a new plan is on its way)
    const double alpha = m_stale ? 0.25 : 0.55;

    for( const TRACK& t : m_copper )
    {
        if( t.m_pts.size() < 2 )
            continue;

        COLOR4D c = settings->GetLayerColor( t.m_layer ).WithAlpha( alpha );
        gal->SetIsFill( true );
        gal->SetFillColor( c );
        gal->SetStrokeColor( c );
        gal->DrawSegmentChain( t.m_pts, std::max( t.m_width, 1.0 * px ) );
    }

    // The power layer's regions (the planning phase): their outlines, in the layer's colour
    if( !m_regions.empty() )
    {
        gal->SetIsFill( false );
        gal->SetIsStroke( true );
        gal->SetLineWidth( 1.5 * px );
        gal->SetStrokeColor( settings->GetLayerColor( m_powerLayer ).WithAlpha( alpha + 0.2 ) );

        for( const std::vector<VECTOR2D>& loop : m_regions )
        {
            if( loop.size() < 3 )
                continue;

            std::vector<VECTOR2D> closed = loop;
            closed.push_back( loop.front() );
            gal->DrawPolyline( closed );
        }
    }

    // Dots: the vias where pads reach the field
    gal->SetIsFill( false );
    gal->SetIsStroke( true );
    gal->SetLineWidth( 1.5 * px );
    gal->SetStrokeColor( aux.WithAlpha( m_stale ? 0.35 : 0.8 ) );

    for( const VECTOR2I& d : m_dots )
        gal->DrawCircle( d, std::max<double>( m_viaRadius, 2 * px ) );

    // Problem pads: ringed
    gal->SetLineWidth( 3 * px );
    gal->SetStrokeColor( magenta );

    for( const RING& ring : m_rings )
        gal->DrawCircle( ring.m_pos, std::max<double>( ring.m_radius, 10 * px ) );

    // Parts the plan moves: the courtyard where it is (faint) and where it goes, its pads
    // there, a line from one to the other
    for( const MOVED& mv : m_moved )
    {
        gal->SetIsFill( false );
        gal->SetIsStroke( true );
        gal->SetLineWidth( 1.5 * px );
        gal->SetStrokeColor( aux.WithAlpha( 0.35 ) );
        gal->DrawRectangle( VECTOR2D( mv.m_from.GetOrigin() ), VECTOR2D( mv.m_from.GetEnd() ) );

        gal->SetLineWidth( 2.5 * px );
        gal->SetStrokeColor( magenta );
        gal->DrawRectangle( VECTOR2D( mv.m_to.GetOrigin() ), VECTOR2D( mv.m_to.GetEnd() ) );
        gal->DrawLine( VECTOR2D( mv.m_from.Centre() ), VECTOR2D( mv.m_to.Centre() ) );

        gal->SetLineWidth( 1.5 * px );

        for( const std::vector<VECTOR2I>& pad : mv.m_pads )
        {
            for( size_t k = 0; k < pad.size(); k++ )
                gal->DrawLine( pad[k], pad[( k + 1 ) % pad.size()] );
        }
    }

    // The bands: their nets' lanes, a tight bundle
    if( !m_bandLanes.empty() )
    {
        const COLOR4D c = laneColor.WithAlpha( m_stale ? 0.45 : 0.85 );

        gal->SetIsFill( true );
        gal->SetFillColor( c );
        gal->SetStrokeColor( c );

        for( const std::vector<VECTOR2D>& lane : m_bandLanes )
        {
            if( lane.size() >= 2 )
                gal->DrawSegmentChain( lane, std::max( m_bandWidth, 1.5 * px ) );
        }

        gal->SetIsFill( false );
    }

    // Saddles: where two shapes' lanes meet, a small diamond
    gal->SetLineWidth( 1.5 * px );
    gal->SetStrokeColor( aux.WithAlpha( 0.7 ) );

    for( const VECTOR2I& s : m_saddles )
    {
        const double r = 5 * px;
        const VECTOR2D c( s );

        gal->DrawLine( c + VECTOR2D( -r, 0 ), c + VECTOR2D( 0, -r ) );
        gal->DrawLine( c + VECTOR2D( 0, -r ), c + VECTOR2D( r, 0 ) );
        gal->DrawLine( c + VECTOR2D( r, 0 ), c + VECTOR2D( 0, r ) );
        gal->DrawLine( c + VECTOR2D( 0, r ), c + VECTOR2D( -r, 0 ) );
    }

    // The shapes: the strokes' curves (the selected one bolder) and their clicked points
    for( int k = 0; k < (int) m_curves.size(); k++ )
    {
        if( m_curves[k].size() < 2 )
            continue;

        gal->SetStrokeColor( k == m_selectedCurve ? aux : aux.WithAlpha( 0.8 ) );
        gal->SetLineWidth( ( k == m_selectedCurve ? 3.5 : 2.5 ) * px );
        gal->DrawPolyline( m_curves[k] );
    }

    gal->SetLineWidth( 1 * px );
    gal->SetStrokeColor( aux.WithAlpha( 0.5 ) );

    for( const std::vector<VECTOR2I>& poly : m_polylines )
    {
        for( size_t k = 1; k < poly.size(); k++ )
            gal->DrawLine( poly[k - 1], poly[k] );
    }

    if( m_rubber && m_rubberFrom )
    {
        gal->SetLineWidth( 1.5 * px );
        gal->DrawLine( *m_rubberFrom, *m_rubber );
    }

    // Handles: hubs round, stroke points square (hollow: shapes do not belong to parts),
    // bigger under the cursor, ringed when their shape is selected
    for( const HANDLE& h : m_handles )
    {
        const double half = ( h.m_hover ? 7 : 5 ) * px;

        gal->SetIsFill( false );
        gal->SetFillColor( aux );
        gal->SetIsStroke( true );
        gal->SetStrokeColor( aux );
        gal->SetLineWidth( 1.5 * px );

        if( h.m_hub )
        {
            gal->DrawCircle( h.m_pos, half * 1.2 );
        }
        else
        {
            gal->DrawRectangle( VECTOR2D( h.m_pos.x - half, h.m_pos.y - half ),
                                VECTOR2D( h.m_pos.x + half, h.m_pos.y + half ) );
        }

        if( h.m_selected )
        {
            gal->SetIsFill( false );
            gal->SetStrokeColor( magenta.WithAlpha( 0.8 ) );
            gal->DrawCircle( h.m_pos, half * 2.2 );
        }
    }

    if( !m_label.IsEmpty() )
    {
        const int glyph = KiROUND( 11 * px );

        gal->ResetTextAttributes();
        gal->SetIsFill( false );
        gal->SetIsStroke( true );
        gal->SetStrokeColor( aux );
        gal->SetLineWidth( 1.5 * px );
        gal->SetGlyphSize( VECTOR2I( glyph, glyph ) );
        gal->SetHorizontalJustify( GR_TEXT_H_ALIGN_LEFT );
        gal->SetVerticalJustify( GR_TEXT_V_ALIGN_BOTTOM );
        gal->BitmapText( m_label, m_labelPos + VECTOR2I( KiROUND( 10 * px ), -KiROUND( 10 * px ) ),
                         ANGLE_0 );
    }
}
