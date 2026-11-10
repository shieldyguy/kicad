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
#include <deque>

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
    m_gaps.clear();

    const PNS::BRAID_BUNDLE* bundle = aPlacer.Bundle();

    if( !bundle )
        return;

    // Nets the fans left out: where the copper stops, to the pad it should reach
    for( const PNS::BRAID_BUNDLE::FAN_GAP& gap : bundle->FanGaps() )
        m_gaps.push_back( { gap.m_lane, gap.m_pad } );

    for( const PNS::BRAID_BUNDLE::PROBLEM& problem : bundle->Problems() )
    {
        if( problem.m_kind != PNS::BRAID_BUNDLE::PROBLEM_KIND::BLOCKED_BOTH )
            continue;

        // A little past both ends, so even a short stretch shows; as wide as the bundle is
        // there, spread or tight
        const double s0 = std::max( 0.0, problem.m_s0 - bundle->Pitch() );
        const double s1 = std::min( bundle->Length(), problem.m_s1 + bundle->Pitch() );
        const int    width = KiROUND( std::max( bundle->WidthAt( s0 ),
                                                std::max( bundle->WidthAt( s1 ),
                                                          bundle->WidthAt( ( s0 + s1 ) / 2.0 ) ) ) );
        BAND         band;

        band.m_width = width;

        for( int k = 0; k <= 16; k++ )
            band.m_spine.push_back( bundle->PointAt( s0 + ( s1 - s0 ) * k / 16.0 ) );

        m_bands.push_back( std::move( band ) );
        m_rings.push_back( { bundle->PointAt( ( problem.m_s0 + problem.m_s1 ) / 2.0 ),
                             width / 2 } );
    }

    // Peel-offs: where an exit has a problem (it would leave from inside the bundle, or before
    // its crossing is done), a band across the bundle there and a ring
    for( const auto& [at, words] : aPlacer.ExitProblemText() )
    {
        const double s0 = std::max( 0.0, at - bundle->Pitch() );
        const double s1 = std::min( bundle->Length(), at + bundle->Pitch() );
        const int    width = KiROUND( bundle->WidthAt( at ) );
        BAND         band;

        band.m_width = width;

        for( int k = 0; k <= 8; k++ )
            band.m_spine.push_back( bundle->PointAt( s0 + ( s1 - s0 ) * k / 8.0 ) );

        m_bands.push_back( std::move( band ) );
        m_rings.push_back( { bundle->PointAt( at ), width / 2 } );
    }

    // Collisions, once counted, body and fans: a ring around what each hits when it is a via,
    // pad or hole (a footprint's pad, the hole of a mounting hole), else around the piece
    if( aPlacer.CollisionsCounted() )
    {
        for( const PNS::BRAID_PLACER::COLLISION& c : aPlacer.CollisionList() )
        {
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


BRAID_OVERLAY::BAND BRAID_OVERLAY::StageBand( const PNS::BRAID_BUNDLE& aBundle, int aStage )
{
    BAND band;

    if( aStage < 0 || aStage >= (int) aBundle.Windows().size() )
        return band;

    const PNS::BRAID_BUNDLE::WINDOW& w = aBundle.Windows()[aStage];

    // A window stands where the lanes are spread
    band.m_width = KiROUND( aBundle.WidthAt( ( w.m_s0 + w.m_s1 ) / 2.0 ) );

    for( int k = 0; k <= 16; k++ )
        band.m_spine.push_back( aBundle.PointAt( w.m_s0 + ( w.m_s1 - w.m_s0 ) * k / 16.0 ) );

    return band;
}


void BRAID_OVERLAY::SetRegroupTarget( const PNS::BRAID_PLACER& aPlacer )
{
    const int hover = aPlacer.RegroupHover();

    if( !aPlacer.IsRegrouping() || hover < 0 || hover != aPlacer.ChosenRegroup() )
        return;

    const auto&               option = aPlacer.RegroupOptions()[hover];
    const PNS::BRAID_BUNDLE*  base = aPlacer.RegroupBase();
    const PNS::BRAID_BUNDLE*  shown = aPlacer.Bundle();
    const int                 net = aPlacer.RegroupNetIndex();

    if( !base || !shown || net < 0 )
        return;

    switch( option.m_regroup.m_kind )
    {
    case PNS::BRAID_PLAN::REGROUP_KIND::CURRENT:
    case PNS::BRAID_PLAN::REGROUP_KIND::JOIN:
        // The stage under the cursor, where it was when the drag began
        m_lit.push_back( StageBand( *base, option.m_stage ) );
        break;

    case PNS::BRAID_PLAN::REGROUP_KIND::ALONE:
        // Its own stage, where the bundle on show puts it
        for( int k = 0; k < shown->Plan()->StageCount(); k++ )
        {
            const std::vector<int>& nets = shown->Plan()->StageNets( k );

            if( std::find( nets.begin(), nets.end(), net ) != nets.end() )
                m_lit.push_back( StageBand( *shown, k ) );
        }

        break;

    case PNS::BRAID_PLAN::REGROUP_KIND::SURFACE:
    {
        // Its lane, the whole way on the front layer
        BAND band;
        band.m_width = KiROUND( shown->TightPitch() * 0.6 );

        for( int k = 0; k <= 64; k++ )
            band.m_spine.push_back( shown->LanePoint( net, shown->Length() * k / 64.0 ) );

        m_lit.push_back( std::move( band ) );
        break;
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

    // Nets left out by the fans: a dashed magenta line from where the copper stops to the pad,
    // and a ring on the pad
    gal->SetLineWidth( 2 * px );

    for( const GAP& gap : m_gaps )
    {
        const VECTOR2D a( gap.m_lane );
        const VECTOR2D b( gap.m_pad );
        const double   length = ( b - a ).EuclideanNorm();
        const double   dash = 8 * px;

        if( length > 0.0 )
        {
            const VECTOR2D t = ( b - a ) / length;

            for( double s = 0.0; s < length; s += 2 * dash )
                gal->DrawLine( a + t * s, a + t * std::min( length, s + dash ) );
        }

        gal->DrawCircle( b, 7 * px );
    }

    // Lit: what the cursor would grab, or the drop target it is over; translucent, edged
    for( const BAND& band : m_lit )
    {
        if( band.m_spine.size() < 2 )
            continue;

        std::vector<VECTOR2D> pts( band.m_spine.begin(), band.m_spine.end() );
        const double          width = std::max<double>( band.m_width, 6 * px );

        gal->SetIsFill( true );
        gal->SetIsStroke( false );
        gal->SetFillColor( bright.WithAlpha( 0.25 ) );
        gal->SetStrokeColor( bright.WithAlpha( 0.25 ) );
        gal->DrawSegmentChain( pts, width );

        gal->SetIsFill( false );
        gal->SetIsStroke( true );
        gal->SetStrokeColor( bright );
        gal->SetLineWidth( 1.5 * px );

        for( double side : { -1.0, 1.0 } )
        {
            std::vector<VECTOR2D> edge;

            for( size_t i = 0; i < pts.size(); i++ )
            {
                VECTOR2D t = pts[std::min( i + 1, pts.size() - 1 )] - pts[i == 0 ? 0 : i - 1];

                if( t.EuclideanNorm() < 1.0 )
                    continue;

                t = t / t.EuclideanNorm();
                edge.push_back( pts[i] + VECTOR2D( -t.y, t.x ) * ( side * width / 2.0 ) );
            }

            if( edge.size() >= 2 )
                gal->DrawPolyline( edge );
        }
    }

    // Where pressing on the bundle would add a spine point: a hollow square
    if( m_addPoint )
    {
        const double   half = 4 * px;
        const VECTOR2D p( *m_addPoint );

        gal->SetIsFill( false );
        gal->SetIsStroke( true );
        gal->SetStrokeColor( bright );
        gal->SetLineWidth( 1.5 * px );
        gal->DrawRectangle( p - VECTOR2D( half, half ), p + VECTOR2D( half, half ) );
    }

    // Dive vias that may be dragged: a via ring with a dot, brighter under the cursor
    const double viaR = std::max<double>( m_viaRadius * 1.4, 5 * px );

    for( const HANDLE& handle : m_handles )
    {
        const COLOR4D  color = handle.m_hover ? bright : aux;
        const VECTOR2D p( handle.m_pos );

        gal->SetStrokeColor( color );
        gal->SetFillColor( color );
        gal->SetIsStroke( true );
        gal->SetLineWidth( ( handle.m_hover ? 3 : 2 ) * px );
        gal->SetIsFill( false );
        gal->DrawCircle( p, viaR );
        gal->SetIsFill( true );
        gal->DrawCircle( p, std::max( viaR / 3, 1.5 * px ) );
    }

    // Peel handles: a hollow diamond off the bundle's edge where each net leaves by a side,
    // brighter under the cursor; the one in hand floats under the cursor, filled
    const double peelR = std::max<double>( m_viaRadius * 1.2, 5 * px );

    auto diamond =
            [&]( const VECTOR2D& aP, bool aFill )
            {
                std::deque<VECTOR2D> pts = { aP + VECTOR2D( peelR, 0 ), aP + VECTOR2D( 0, peelR ),
                                             aP - VECTOR2D( peelR, 0 ), aP - VECTOR2D( 0, peelR ) };
                gal->SetIsFill( aFill );
                gal->DrawPolygon( pts );
            };

    for( const HANDLE& handle : m_peels )
    {
        const COLOR4D color = handle.m_hover ? bright : aux;

        gal->SetStrokeColor( color );
        gal->SetFillColor( color.WithAlpha( 0.4 ) );
        gal->SetIsStroke( true );
        gal->SetLineWidth( ( handle.m_hover ? 3 : 2 ) * px );
        diamond( VECTOR2D( handle.m_pos ), handle.m_hover );
    }

    if( m_peelFloating )
    {
        gal->SetStrokeColor( bright );
        gal->SetFillColor( bright.WithAlpha( 0.5 ) );
        gal->SetIsStroke( true );
        gal->SetLineWidth( 3 * px );
        diamond( VECTOR2D( *m_peelFloating ), true );
    }

    // The layer pair, a little above and right of the bundle's start, at a fixed screen size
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
        gal->BitmapText( m_label, m_labelPos + VECTOR2I( KiROUND( 8 * px ), -KiROUND( 8 * px ) ),
                         ANGLE_0 );
    }

    // The layer change, named beside the bundle where it happens: "to B.Cu"
    if( !m_changeLabel.IsEmpty() )
    {
        const int glyph = KiROUND( 11 * px );

        gal->ResetTextAttributes();
        gal->SetIsFill( false );
        gal->SetIsStroke( true );
        gal->SetStrokeColor( aux );
        gal->SetLineWidth( 1.5 * px );
        gal->SetGlyphSize( VECTOR2I( glyph, glyph ) );
        gal->SetHorizontalJustify( GR_TEXT_H_ALIGN_CENTER );
        gal->SetVerticalJustify( GR_TEXT_V_ALIGN_CENTER );
        gal->BitmapText( m_changeLabel, m_changePos, ANGLE_0 );
    }

    // The via in hand, under the cursor: bright and filled over an open target, else a grey
    // ring (dropping there keeps things as they are)
    if( m_floating )
    {
        const VECTOR2D p( m_floating->m_pos );
        const COLOR4D  color = m_floating->m_onTarget ? bright : grey;

        gal->SetStrokeColor( color );
        gal->SetFillColor( color.WithAlpha( 0.5 ) );
        gal->SetIsStroke( true );
        gal->SetIsFill( m_floating->m_onTarget );
        gal->SetLineWidth( 3 * px );
        gal->DrawCircle( p, viaR );
        gal->SetIsFill( true );
        gal->SetFillColor( color );
        gal->DrawCircle( p, std::max( viaR / 3, 1.5 * px ) );
    }
}
