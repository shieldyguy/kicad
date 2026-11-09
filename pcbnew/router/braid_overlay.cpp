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


#include "braid_overlay.h"

#include <algorithm>

#include <board_item.h>
#include <gal/graphics_abstraction_layer.h>
#include <gal/painter.h>
#include <layer_ids.h>
#include <view/view.h>

#include "pns_braid_placer.h"

using namespace KIGFX;


BRAID_OVERLAY::BRAID_OVERLAY() :
        EDA_ITEM( nullptr, NOT_USED )   // Never added to a board
{
}


std::vector<int> BRAID_OVERLAY::ViewGetLayers() const
{
    return { LAYER_GP_OVERLAY };
}


const BOX2I BRAID_OVERLAY::ViewBBox() const
{
    BOX2I bbox;
    bbox.SetMaximum();
    return bbox;
}


void BRAID_OVERLAY::SetMarks( const PNS::BRAID_PLACER& aPlacer )
{
    m_bands.clear();
    m_rings.clear();

    const PNS::BRAID_BUNDLE* bundle = aPlacer.Bundle();

    if( !bundle )
        return;

    const int width = KiROUND( 2.0 * bundle->HalfWidth() + bundle->Pitch() );

    for( const PNS::BRAID_BUNDLE::PROBLEM& problem : bundle->Problems() )
    {
        if( problem.m_kind != PNS::BRAID_BUNDLE::PROBLEM_KIND::BLOCKED_BOTH )
            continue;

        // A little past both ends, so even a short stretch shows
        const double s0 = std::max( 0.0, problem.m_s0 - bundle->Pitch() );
        const double s1 = std::min( bundle->Length(), problem.m_s1 + bundle->Pitch() );
        BAND         band;

        band.m_width = width;

        for( int k = 0; k <= 16; k++ )
            band.m_spine.push_back( bundle->PointAt( s0 + ( s1 - s0 ) * k / 16.0 ) );

        m_bands.push_back( std::move( band ) );
        m_rings.push_back( { bundle->PointAt( ( problem.m_s0 + problem.m_s1 ) / 2.0 ),
                             width / 2 } );
    }

    // Body collisions, once counted: a ring around what each hits when it is a via, pad or
    // hole (a footprint's pad, the hole of a mounting hole), else around the piece
    if( aPlacer.CollisionsCounted() )
    {
        for( const PNS::BRAID_PLACER::COLLISION& c : aPlacer.CollisionList() )
        {
            if( !c.m_body )
                continue;

            VECTOR2I at = ( c.m_seg.A + c.m_seg.B ) / 2;

            if( c.m_obstacleParent
                && ( c.m_obstacleKind == PNS::ITEM::VIA_T || c.m_obstacleKind == PNS::ITEM::SOLID_T
                     || c.m_obstacleKind == PNS::ITEM::HOLE_T ) )
            {
                at = c.m_obstacleParent->GetPosition();
            }

            m_rings.push_back( { at, bundle->Pitch() } );
        }
    }
}


void BRAID_OVERLAY::ViewDraw( int aLayer, VIEW* aView ) const
{
    GAL*             gal = aView->GetGAL();
    RENDER_SETTINGS* settings = aView->GetPainter()->GetSettings();
    COLOR4D          aux = settings->GetLayerColor( LAYER_AUX_ITEMS );

    if( gal->GetClearColor().Distance( aux ) < 0.5 )
        aux.Invert();

    const COLOR4D magenta( 1.0, 0.0, 1.0, 1.0 );
    const COLOR4D grey( 0.55, 0.55, 0.55, 0.9 );
    const COLOR4D bright( 0.0, 1.0, 1.0, 1.0 );

    GAL_SCOPED_ATTRS scopedAttrs( *gal, GAL_SCOPED_ATTRS::ALL_ATTRS );
    gal->SetLayerDepth( gal->GetMinDepth() );

    const double px = aView->ToWorld( 1.0 );

    // The marks: a translucent magenta band over each blocked stretch, edged, and rings
    for( const BAND& band : m_bands )
    {
        gal->SetIsFill( true );
        gal->SetIsStroke( false );
        gal->SetFillColor( magenta.WithAlpha( 0.35 ) );
        gal->SetStrokeColor( magenta.WithAlpha( 0.35 ) );

        std::vector<VECTOR2D> pts( band.m_spine.begin(), band.m_spine.end() );
        gal->DrawSegmentChain( pts, std::max<double>( band.m_width, 12 * px ) );

        // Hatch across it, every lane-pitch or so, so it reads even over magenta-ish copper
        gal->SetIsFill( false );
        gal->SetIsStroke( true );
        gal->SetStrokeColor( magenta );
        gal->SetLineWidth( 2 * px );

        const double half = std::max<double>( band.m_width, 12 * px ) / 2.0;

        for( size_t i = 0; i + 1 < pts.size(); i++ )
        {
            VECTOR2D t = ( pts[i + 1] - pts[i] );

            if( t.EuclideanNorm() < 1.0 )
                continue;

            t = t / t.EuclideanNorm();
            VECTOR2D n( -t.y, t.x );

            gal->DrawLine( pts[i] - n * half - t * half / 2, pts[i] + n * half + t * half / 2 );

            if( i == 0 || i + 2 == pts.size() )
            {
                const VECTOR2D& e = i == 0 ? pts[0] : pts.back();
                gal->DrawLine( e - n * half, e + n * half );
            }
        }
    }

    gal->SetIsFill( false );
    gal->SetIsStroke( true );
    gal->SetStrokeColor( magenta );
    gal->SetLineWidth( 3 * px );

    for( const RING& ring : m_rings )
        gal->DrawCircle( ring.m_pos, std::max<double>( ring.m_radius, 10 * px ) );

    // Ghosts of a regroup drag: a ring where the handle would be, its cost beside it
    const double ghostR = std::max<double>( m_viaRadius * 1.6, 7 * px );

    gal->SetGlyphSize( VECTOR2D( 11 * px, 11 * px ) );
    gal->SetHorizontalJustify( GR_TEXT_H_ALIGN_LEFT );
    gal->SetVerticalJustify( GR_TEXT_V_ALIGN_CENTER );
    gal->SetTextMirrored( false );
    gal->SetFontBold( false );
    gal->SetFontItalic( false );
    gal->SetFontUnderlined( false );

    for( const GHOST& ghost : m_ghosts )
    {
        const COLOR4D color = ghost.m_available ? ( ghost.m_chosen ? bright : aux ) : grey;

        gal->SetStrokeColor( color );
        gal->SetFillColor( color.WithAlpha( 0.4 ) );
        gal->SetIsFill( ghost.m_chosen );
        gal->SetIsStroke( true );
        gal->SetLineWidth( ( ghost.m_chosen ? 3 : 1.5 ) * px );
        gal->DrawCircle( ghost.m_pos, ghostR );

        if( !ghost.m_available )
        {
            const VECTOR2D d( ghostR * 0.7, ghostR * 0.7 );
            gal->DrawLine( VECTOR2D( ghost.m_pos ) - d, VECTOR2D( ghost.m_pos ) + d );
            gal->DrawLine( VECTOR2D( ghost.m_pos ) + VECTOR2D( d.x, -d.y ),
                           VECTOR2D( ghost.m_pos ) - VECTOR2D( d.x, -d.y ) );
        }

        gal->SetIsFill( false );
        gal->SetLineWidth( 1.5 * px );
        gal->BitmapText( ghost.m_label, VECTOR2I( ghost.m_pos ) + VECTOR2I( KiROUND( ghostR + 4 * px ), 0 ),
                         ANGLE_HORIZONTAL );
    }

    // Regroup handles: a via ring with a dot for a dive via, a small diamond for a front
    // layer net; brighter under the cursor or in hand
    const double viaR = std::max<double>( m_viaRadius * 1.4, 5 * px );
    const double diamond = 5 * px;

    for( const HANDLE& handle : m_handles )
    {
        const bool    lit = handle.m_hover || handle.m_active;
        const COLOR4D color = lit ? bright : aux;
        const VECTOR2D p( handle.m_pos );

        gal->SetStrokeColor( color );
        gal->SetFillColor( color );
        gal->SetIsStroke( true );
        gal->SetLineWidth( ( lit ? 3 : 2 ) * px );

        if( handle.m_dives )
        {
            gal->SetIsFill( false );
            gal->DrawCircle( p, viaR );
            gal->SetIsFill( true );
            gal->DrawCircle( p, std::max( viaR / 3, 1.5 * px ) );
        }
        else
        {
            gal->SetIsFill( false );
            gal->DrawLine( p + VECTOR2D( 0, -diamond ), p + VECTOR2D( diamond, 0 ) );
            gal->DrawLine( p + VECTOR2D( diamond, 0 ), p + VECTOR2D( 0, diamond ) );
            gal->DrawLine( p + VECTOR2D( 0, diamond ), p + VECTOR2D( -diamond, 0 ) );
            gal->DrawLine( p + VECTOR2D( -diamond, 0 ), p + VECTOR2D( 0, -diamond ) );
        }
    }
}
