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

#include "route_field_tool.h"

#include <cctype>
#include <set>

#include <board.h>
#include <board_commit.h>
#include <footprint.h>
#include <pad.h>
#include <pcb_edit_frame.h>
#include <pcb_painter.h>
#include <project.h>
#include <project/project_file.h>
#include <tool/actions.h>
#include <tool/tool_manager.h>
#include <netinfo.h>
#include <tools/pcb_actions.h>
#include <tools/pcb_selection_tool.h>
#include <view/view.h>
#include <view/view_controls.h>
#include <widgets/wx_infobar.h>
#include <zone.h>
#include <wx/utils.h>

#include <generators/pcb_route_field.h>
#include <generators/route_field_run.h>

#include "field_overlay.h"
#include "field_panel.h"
#include "field_settings.h"
#include "field_worker.h"


/// Edit a routed field again: posted by PCB_ROUTE_FIELD::ShowPropertiesDialog() (double-click,
/// E), its parameter the field.
static const TOOL_ACTION ACT_EditField( TOOL_ACTION_ARGS()
        .Name( "pcbnew.RouteField.Edit" )
        .Scope( AS_GLOBAL )
        .Flags( AF_ACTIVATE ) );

/// The Field pane asks: run in the tool's loop (Route commits there).
static const TOOL_ACTION ACT_FieldRoute( TOOL_ACTION_ARGS()
        .Name( "pcbnew.RouteField.Route" )
        .Scope( AS_GLOBAL ) );


/// The tool's keys: none of them is a board editor hotkey (H, P, B, O, ... are), so they reach
/// the tool as plain key presses.
static constexpr int KEY_HUB = 'C';
static constexpr int KEY_PEN = 'I';
static constexpr int KEY_ROUND = 'S';
static constexpr int KEY_BAND = 'J';


ROUTE_FIELD_TOOL::ROUTE_FIELD_TOOL() :
        PCB_TOOL_BASE( "pcbnew.RouteField" ),
        m_editor( m_def )
{
}


ROUTE_FIELD_TOOL::~ROUTE_FIELD_TOOL()
{
    m_alive.reset();
    m_worker.reset();   // joins the planning thread
}


bool ROUTE_FIELD_TOOL::Init()
{
    return true;
}


void ROUTE_FIELD_TOOL::Reset( RESET_REASON aReason )
{
    if( aReason == MODEL_RELOAD || aReason == SUPERMODEL_RELOAD )
    {
        // Another board: nothing of this one's field is kept
        m_def = FIELD_DEF();
        m_editor.Clear();
        m_scene.reset();
        m_result.reset();
        m_meters.reset();
        m_hidden.clear();
        m_projectSettings.reset();
    }
}


PCB_EDIT_FRAME* ROUTE_FIELD_TOOL::editFrame() const
{
    return dynamic_cast<PCB_EDIT_FRAME*>( frame() );
}


std::vector<wxString> ROUTE_FIELD_TOOL::selectedNets()
{
    std::vector<wxString> nets;
    std::set<int>         seen;

    auto take = [&]( const BOARD_CONNECTED_ITEM* aItem )
                {
                    if( aItem && aItem->GetNetCode() > 0 && seen.insert( aItem->GetNetCode() ).second )
                        nets.push_back( aItem->GetNetname() );
                };

    if( PCB_SELECTION_TOOL* selTool = m_toolMgr->GetTool<PCB_SELECTION_TOOL>() )
    {
        for( EDA_ITEM* item : selTool->GetSelection() )
        {
            if( item->Type() == PCB_FOOTPRINT_T )
            {
                for( const PAD* pad : static_cast<FOOTPRINT*>( item )->Pads() )
                    take( pad );
            }
            else if( BOARD_CONNECTED_ITEM* bci = dynamic_cast<BOARD_CONNECTED_ITEM*>( item ) )
            {
                take( bci );
            }
        }
    }

    // The nets highlighted (the net inspector highlights the nets picked in it)
    if( KIGFX::RENDER_SETTINGS* rs = view()->GetPainter()->GetSettings();
        rs && rs->IsHighlightEnabled() )
    {
        for( int code : rs->GetHighlightNetCodes() )
        {
            const NETINFO_ITEM* net = board()->FindNet( code );

            if( code > 0 && net && seen.insert( code ).second )
                nets.push_back( net->GetNetname() );
        }
    }

    return nets;
}


const PAD* ROUTE_FIELD_TOOL::padAt( const VECTOR2I& aPos ) const
{
    for( const FOOTPRINT* foot : board()->Footprints() )
    {
        for( const PAD* pad : foot->Pads() )
        {
            if( pad->GetNetCode() > 0 && pad->HitTest( aPos ) )
                return pad;
        }
    }

    return nullptr;
}


void ROUTE_FIELD_TOOL::bandKey( const VECTOR2I& aPos, bool aShift )
{
    const int  sel = m_editor.Selected();
    const PAD* pad = padAt( aPos );

    m_note.clear();

    if( sel < 0 || sel >= (int) m_def.m_shapes.size() || !m_def.m_shapes[sel].CanBand() )
    {
        m_note = _( "A band is on a tail: select a stroke started on a hub's handle, then J." );
        updatePanel();
        return;
    }

    const FIELD_SHAPE& shape = m_def.m_shapes[sel];

    if( aShift )
    {
        // A peel: the band's net under the cursor leaves the band on the way, or rides again
        if( !pad || !shape.IsBand() || !shape.HasBandNet( pad->GetNetname() ) )
        {
            m_note = _( "Shift+J on a pad of one of the band's nets peels that net off the "
                        "band." );
            updatePanel();
            return;
        }

        const wxString net = pad->GetNetname();

        m_editor.TogglePeelNet( sel, net );
        m_note = wxString::Format( m_def.m_shapes[sel].IsPeeled( net )
                                           ? _( "%s leaves the band on the way." )
                                           : _( "%s rides the band to its end." ),
                                   net );
    }
    else if( pad )
    {
        // The pad's net onto the band or off it
        const wxString net = pad->GetNetname();
        const bool     was = shape.HasBandNet( net );

        m_editor.ToggleBandNet( sel, net );
        m_note = wxString::Format( was ? _( "%s off the band." ) : _( "%s on the band." ), net );
    }
    else if( !m_picked.empty() )
    {
        // The nets selected when the tool started: the band's, used up
        m_editor.SetBand( sel, m_picked );
        m_note = wxString::Format( _( "A band of the %d nets selected." ),
                                   (int) m_def.m_shapes[sel].m_bandNets.size() );
        m_picked.clear();
    }
    else if( shape.IsBand() )
    {
        m_editor.SetBand( sel, {} );
        m_note = _( "No band now." );
    }
    else
    {
        m_note = _( "Select the nets' pads first (before Route Field), or J on a pad to add its "
                    "net." );
        updatePanel();
        return;
    }

    shapeChanged();
}


PCB_ROUTE_FIELD* ROUTE_FIELD_TOOL::boardField() const
{
    for( PCB_GENERATOR* gen : board()->Generators() )
    {
        if( PCB_ROUTE_FIELD* field = dynamic_cast<PCB_ROUTE_FIELD*>( gen ) )
            return field;
    }

    return nullptr;
}


int ROUTE_FIELD_TOOL::Start( const TOOL_EVENT& aEvent )
{
    return run( boardField() );
}


int ROUTE_FIELD_TOOL::EditField( const TOOL_EVENT& aEvent )
{
    PCB_ROUTE_FIELD* field = dynamic_cast<PCB_ROUTE_FIELD*>( aEvent.Parameter<PCB_GENERATOR*>() );
    return run( field ? field : boardField() );
}


FIELD_PROJECT_SETTINGS* ROUTE_FIELD_TOOL::projectSettings()
{
    if( !frame() )
        return nullptr;

    JSON_SETTINGS* file = &frame()->Prj().GetProjectFile();

    // Attached to the project file in use; a project file that went released it
    if( !m_projectSettings || m_projectSettings->GetParent() != file )
        m_projectSettings = std::make_unique<FIELD_PROJECT_SETTINGS>( file );

    return m_projectSettings.get();
}


void ROUTE_FIELD_TOOL::keepSettings()
{
    // Written with the project file (saving the board saves it)
    if( FIELD_PROJECT_SETTINGS* kept = projectSettings() )
        kept->TakeFrom( m_def );
}


// ---- Planning ----


void ROUTE_FIELD_TOOL::sceneChanged()
{
    PCB_ROUTE_FIELD* field = boardField();
    auto             scene = std::make_shared<FIELD_SCENE>();

    // An old save's parts, converted once
    FieldMigrate( m_def, board() );

    FieldBuildScene( board(), m_def, field ? field->CopperIds() : std::set<KIID>(), *scene );
    m_scene = scene;

    // Copper committed or undone comes and goes: what the field owns now is hidden
    hideCopper( true );
    shapeChanged();
}


void ROUTE_FIELD_TOOL::shapeChanged( bool aPlan, bool aWarm )
{
    m_families = FIELD_FAMILIES();
    m_shapes = FIELD_SHAPES();

    if( m_scene && m_scene->m_layers.Ok()
        && FieldShapes( m_def, m_shapes, nullptr, board(), m_scene.get() ) )
    {
        m_families = FieldFamilies( m_shapes, board()->GetBoardEdgesBoundingBox(),
                                    m_scene->m_scene.rules, &m_scene->m_scene.pads, 48,
                                    m_scene->SkipNets() );
    }

    if( aPlan )
        submit( aWarm );

    updateOverlay();
    updatePanel();
    showShape();
}


void ROUTE_FIELD_TOOL::submit( bool aWarm )
{
    if( !m_scene || !m_worker )
        return;

    // A scene whose shapes were missing when it was built: build it again (cheap)
    if( !m_scene->m_why.IsEmpty() )
    {
        PCB_ROUTE_FIELD* field = boardField();
        auto             scene = std::make_shared<FIELD_SCENE>();

        if( !FieldBuildScene( board(), m_def, field ? field->CopperIds() : std::set<KIID>(),
                              *scene ) )
        {
            m_scene = scene;
            return;
        }

        m_scene = scene;
    }

    // The shapes as the definition has them now (the scene was built with them as they were)
    FIELD_SHAPES shapes;

    if( !FieldShapes( m_def, shapes, nullptr, board(), m_scene.get() ) )
        return;

    m_shapes = shapes;
    m_asked = m_worker->Submit( m_scene, shapes, aWarm );
}


void ROUTE_FIELD_TOOL::planned( std::shared_ptr<FIELD_RESULT> aResult )
{
    if( !m_running || !aResult )
        return;

    // Results come in order; an older one than shown is dropped
    if( m_result && aResult->m_id < m_result->m_id )
        return;

    m_result = aResult;
    m_progress.clear();

    if( aResult->Ok() )
    {
        m_meters = FieldMeters( aResult->m_plan, *aResult->m_scene, board(), &aResult->m_shapes );
        m_meters->m_warm = aResult->m_warm;
    }
    else
    {
        m_meters.reset();
    }

    updateOverlay();
    updatePanel();
}


// ---- Showing ----


void ROUTE_FIELD_TOOL::hideCopper( bool aHide )
{
    // What was hidden comes back first (some of it may be gone: undone, replaced)
    for( const KIID& id : m_hidden )
    {
        if( BOARD_ITEM* item = board()->ResolveItem( id, true ) )
            view()->Hide( item, false );
    }

    m_hidden.clear();

    PCB_ROUTE_FIELD* field = boardField();

    if( !aHide || !field )
        return;

    for( BOARD_ITEM* item : field->Copper() )
    {
        view()->Hide( item, true );
        m_hidden.push_back( item->m_Uuid );
    }
}


void ROUTE_FIELD_TOOL::updateOverlay()
{
    if( !m_overlay )
        return;

    FIELD_OVERLAY& o = *m_overlay;

    o.m_lanes = m_families.m_lanes;
    o.m_hops = m_families.m_hops;
    o.m_curves = m_families.m_curves;

    if( !m_families.m_shape.empty() )
        o.m_curves.push_back( m_families.m_shape );

    o.m_saddles = m_families.m_saddles;
    o.m_bandLanes.clear();

    for( const FIELD_FAMILIES::BAND_LANE& lane : m_families.m_bandLanes )
        o.m_bandLanes.push_back( lane.m_pts );

    o.m_polylines.clear();
    o.m_handles.clear();
    o.m_rubber.reset();
    o.m_rubberFrom.reset();
    o.m_selectedCurve = -1;

    if( m_scene && m_scene->m_layers.Ok() )
    {
        o.m_laneLayer = m_scene->m_layers.m_layer[FIELD_LANE];
        o.m_hopLayer = m_scene->m_layers.m_layer[FIELD_HOP];
        o.m_bandWidth = pcbIUScale.mmToIU( m_scene->m_scene.rules.track );
    }

    int curve = 0;

    for( int s = 0; s < (int) m_def.m_shapes.size(); s++ )
    {
        const FIELD_SHAPE& shape = m_def.m_shapes[s];
        const bool         selected = s == m_editor.Selected();

        if( shape.m_kind == FIELD_SHAPE::KIND::STROKE )
        {
            o.m_polylines.push_back( shape.m_points );

            // The curves come in the shapes' order, complete strokes only
            if( shape.Complete() && m_shapes.m_field )
            {
                if( selected )
                    o.m_selectedCurve = curve;

                curve++;
            }
            else if( selected && !m_shapes.m_field )
            {
                o.m_selectedCurve = 0;
            }
        }

        for( int i = 0; i < (int) shape.m_points.size(); i++ )
        {
            // A tail's first point is its hub's handle
            if( i == 0 && shape.IsTail() )
                continue;

            FIELD_OVERLAY::HANDLE h;
            h.m_pos = shape.m_points[i];
            h.m_hover = m_hover && m_hover->first == s && m_hover->second == i;
            h.m_selected = selected;
            h.m_hub = shape.IsHub();
            o.m_handles.push_back( h );
        }
    }

    if( m_editor.Drawing() )
    {
        const FIELD_SHAPE& stroke = m_def.m_shapes[m_editor.DrawingShape()];

        o.m_rubber = m_editor.Hover();

        if( !stroke.m_points.empty() )
            o.m_rubberFrom = stroke.m_points.back();
    }

    // The plan come back: its copper, dots and problem pads
    o.m_copper.clear();
    o.m_regions.clear();
    o.m_dots.clear();
    o.m_rings.clear();
    o.m_stale = m_worker && m_result && m_asked > m_result->m_id;

    if( m_result && m_result->Ok() )
    {
        const FIELD_SCENE& sc = *m_result->m_scene;

        o.m_viaRadius = pcbIUScale.mmToIU( sc.m_scene.rules.via / 2 );

        for( const fp::NetPlan& np : m_result->m_plan.nets )
        {
            for( const fp::Track& t : np.tracks )
            {
                if( t.layer < 0 || t.layer > 2 )
                    continue;

                FIELD_OVERLAY::TRACK tr;
                tr.m_layer = sc.m_layers.m_layer[t.layer];
                tr.m_width = pcbIUScale.mmToIU( t.width );
                tr.m_pts = FieldPathPoints( t.path );
                o.m_copper.push_back( std::move( tr ) );
            }

            for( const fp::Via& v : np.vias )
            {
                o.m_dots.push_back( VECTOR2I( pcbIUScale.mmToIU( v.at.x ),
                                              pcbIUScale.mmToIU( v.at.y ) ) );
            }
        }

        if( sc.m_layers.m_power != UNDEFINED_LAYER )
            o.m_powerLayer = sc.m_layers.m_power;

        for( const fp::PlaneOut& pl : m_result->m_plan.planes )
        {
            for( const std::vector<fp::V>& loop : pl.outline )
            {
                std::vector<VECTOR2D> pts;

                for( const fp::V& q : loop )
                    pts.emplace_back( pcbIUScale.mmToIU( q.x ), pcbIUScale.mmToIU( q.y ) );

                o.m_regions.push_back( std::move( pts ) );
            }

            // Their holes, drawn as outlines too (the background's: its plugs)
            for( const std::vector<std::vector<fp::V>>& holes : pl.holes )
            {
                for( const std::vector<fp::V>& loop : holes )
                {
                    std::vector<VECTOR2D> pts;

                    for( const fp::V& q : loop )
                        pts.emplace_back( pcbIUScale.mmToIU( q.x ), pcbIUScale.mmToIU( q.y ) );

                    o.m_regions.push_back( std::move( pts ) );
                }
            }
        }
    }

    // Parts the plan moves: where each was (faint) and goes, its pads there, a line between
    o.m_moved.clear();

    if( m_result && m_result->Ok() && m_meters && !m_result->m_warm )
    {
        for( const FIELD_METERS::MOVED& mv : m_meters->m_moves )
        {
            FIELD_OVERLAY::MOVED om;
            om.m_from = mv.m_from;
            om.m_to = mv.m_to;

            for( const fp::PadIn& p : m_result->m_scene->m_scene.pads )
            {
                if( wxString::FromUTF8( p.ref ) != mv.m_ref )
                    continue;

                std::vector<VECTOR2I> outline;

                if( p.kind == fp::PadIn::POLY && p.poly.size() >= 3 )
                {
                    for( const fp::V& q : p.poly )
                        outline.emplace_back( pcbIUScale.mmToIU( q.x ), pcbIUScale.mmToIU( q.y ) );
                }
                else
                {
                    const double r = p.r;
                    const double x0 = std::min( p.a.x, p.kind == fp::PadIn::OVAL ? p.b.x : p.a.x ) - r;
                    const double x1 = std::max( p.a.x, p.kind == fp::PadIn::OVAL ? p.b.x : p.a.x ) + r;
                    const double y0 = std::min( p.a.y, p.kind == fp::PadIn::OVAL ? p.b.y : p.a.y ) - r;
                    const double y1 = std::max( p.a.y, p.kind == fp::PadIn::OVAL ? p.b.y : p.a.y ) + r;

                    for( const fp::V& q : { fp::V( x0, y0 ), fp::V( x1, y0 ), fp::V( x1, y1 ),
                                            fp::V( x0, y1 ) } )
                    {
                        outline.emplace_back( pcbIUScale.mmToIU( q.x ), pcbIUScale.mmToIU( q.y ) );
                    }
                }

                om.m_pads.push_back( outline );
            }

            o.m_moved.push_back( om );
        }
    }

    if( m_meters )
    {
        for( const FIELD_METERS::LEFT& l : m_meters->m_stuckPads )
            o.m_rings.push_back( { l.m_box.Centre(), (int) ( VECTOR2D( l.m_box.GetSize() ).EuclideanNorm() / 2 ) } );

        // A net left out: a ring on each of its pads
        for( const FIELD_METERS::LEFT& l : m_meters->m_leftOut )
        {
            for( FOOTPRINT* foot : board()->Footprints() )
            {
                for( PAD* pad : foot->Pads() )
                {
                    if( pad->GetNetname() == l.m_net )
                    {
                        const BOX2I b = pad->GetBoundingBox();
                        o.m_rings.push_back( { b.Centre(), (int) ( VECTOR2D( b.GetSize() ).EuclideanNorm() / 2 ) } );
                    }
                }
            }
        }
    }

    // The words by the first shape
    o.m_label.clear();

    if( const FIELD_SHAPE* shape = m_def.Planned() )
    {
        o.m_labelPos = shape->m_points.front();

        if( m_scene && !m_scene->m_why.IsEmpty() )
            o.m_label = m_scene->m_why;
        else if( !m_families.m_why.IsEmpty() )
            o.m_label = m_families.m_why;
        else if( o.m_stale )
            o.m_label = _( "planning..." );
        else if( m_meters )
            o.m_label = wxString::Format( _( "%d of %d connections" ), m_meters->m_connections,
                                          m_meters->m_needed );
    }

    view()->Update( m_overlay.get() );
    view()->MarkDirty();

    if( frame() && frame()->GetCanvas() )
        frame()->GetCanvas()->Refresh();
}


void ROUTE_FIELD_TOOL::updatePanel()
{
    PCB_EDIT_FRAME* ef = editFrame();

    if( !ef || !ef->GetFieldPanel() )
        return;

    wxString status;
    wxString keys = wxString::Format( _( "Hub %c, pen %c; S round or open ends; J: a band of the "
                                         "nets selected, J on a pad its net on or off the band, "
                                         "Shift+J on a pad a peel." ),
                                      KEY_HUB, KEY_PEN );

    if( !m_note.IsEmpty() )
        status = m_note;
    else if( m_scene && !m_scene->m_why.IsEmpty() )
        status = m_scene->m_why;
    else if( m_editor.Drawing() )
        status = _( "Click points; double-click or Enter ends the stroke (on a hub's handle it "
                    "becomes its tail).  Esc ends it." );
    else if( !m_def.Planned() )
        status = ( m_tool == 0 ? _( "Click to drop a hub." )
                               : _( "Click points for a stroke (start on a hub's handle for a "
                                    "tail); double-click or Enter ends it." ) )
                 + wxS( "  " ) + keys;
    else if( m_result && !m_result->Ok() )
        status = wxString::Format( _( "The planner stopped: %s" ),
                                   wxString::FromUTF8( m_result->m_error ) );
    else if( m_worker && ( !m_result || m_asked > m_result->m_id ) )
        status = m_progress.IsEmpty() ? _( "Planning..." ) : m_progress;
    else if( m_result && m_result->m_warm )
        status = _( "A quick plan while dragging; let go for the full plan." );
    else if( m_meters && !m_meters->m_moves.empty() )
    {
        wxString refs;

        for( const FIELD_METERS::MOVED& mv : m_meters->m_moves )
            refs += ( refs.IsEmpty() ? wxString() : wxString( wxS( ", " ) ) ) + mv.m_ref;

        status = wxString::Format( _( "Planned, with parts moved.  Enter or Route puts it on the "
                                      "board and moves %s (one undo puts them back)." ),
                                   refs )
                 + wxS( "  " ) + keys;
    }
    else
        status = _( "Planned.  Enter or Route puts it on the board." ) + wxS( "  " ) + keys;

    ef->GetFieldPanel()->ShowMeters( m_meters ? &*m_meters : nullptr, m_scene.get(), status );

    if( frame() )
        frame()->SetStatusText( status );
}


void ROUTE_FIELD_TOOL::showShape()
{
    PCB_EDIT_FRAME* ef = editFrame();

    if( !ef || !ef->GetFieldPanel() )
        return;

    const int k = m_editor.Selected();

    if( k < 0 || k >= (int) m_def.m_shapes.size() )
    {
        ef->GetFieldPanel()->ShowShape( nullptr, wxEmptyString );
        return;
    }

    const FIELD_SHAPE& shape = m_def.m_shapes[k];
    wxString           words;

    if( shape.IsHub() )
    {
        words = wxString::Format( _( "Hub %s" ), shape.m_id );
    }
    else
    {
        words = shape.IsTail() ? wxString::Format( _( "Stroke %s: a tail of %s" ), shape.m_id,
                                                   shape.m_from )
                               : wxString::Format( _( "Stroke %s" ), shape.m_id );

        words += wxString::Format( _( "; %s start, %s end" ),
                                   shape.IsTail() || shape.m_roundStart ? _( "round" ) : _( "open" ),
                                   shape.m_roundEnd ? _( "round" ) : _( "open" ) );

        if( shape.IsBand() )
        {
            words += _( "; J replaces its nets with those selected, J on a pad adds or removes "
                        "its net, Shift+J on a pad peels it" );
        }
        else if( shape.CanBand() )
        {
            words += m_picked.empty()
                             ? _( "; select the nets' pads before Route Field, then J makes it a "
                                  "band (or J on a pad)" )
                             : wxString::Format( _( "; J makes it a band of the %d nets "
                                                    "selected" ),
                                                 (int) m_picked.size() );
        }
    }

    ef->GetFieldPanel()->ShowShape( &shape, words );
}


void ROUTE_FIELD_TOOL::zoomTo( const BOX2I& aBox )
{
    if( aBox.GetWidth() <= 0 && aBox.GetHeight() <= 0 )
        return;

    BOX2I box = aBox;
    box.Inflate( std::max( box.GetWidth(), box.GetHeight() ) + pcbIUScale.mmToIU( 2 ) );

    view()->SetViewport( BOX2D( box.GetOrigin(), box.GetSize() ) );
    view()->SetCenter( aBox.Centre() );

    if( frame() && frame()->GetCanvas() )
        frame()->GetCanvas()->Refresh();
}


void ROUTE_FIELD_TOOL::connectPanel()
{
    PCB_EDIT_FRAME* ef = editFrame();

    if( !ef || !ef->GetFieldPanel() )
        return;

    FIELD_PANEL*       panel = ef->GetFieldPanel();
    FIELD_PANEL_EVENTS events;

    events.m_settingsChanged =
            [this, panel]()
            {
                if( !m_running )
                    return;

                FIELD_SETTINGS st = panel->ReadSettings( m_def.m_settings );

                if( st == m_def.m_settings )
                    return;

                m_def.m_settings = st;
                keepSettings();
                sceneChanged();
            };

    events.m_tool =
            [this]( int aTool )
            {
                m_tool = aTool;
                updatePanel();
            };

    // Route commits: in the tool's loop, at once (a posted action waits for the next event)
    events.m_route = [this]() { m_toolMgr->RunAction( ACT_FieldRoute ); };

    events.m_clear =
            [this]()
            {
                if( !m_running )
                    return;

                m_editor.Clear();
                m_hover.reset();
                m_result.reset();
                m_meters.reset();
                shapeChanged();
            };

    events.m_zoomTo = [this]( const BOX2I& aBox ) { zoomTo( aBox ); };

    // The blend: the overlay follows the dial and a warm plan with it, a cold plan when it is
    // let go
    events.m_blend =
            [this]( double aMm, bool aFinal )
            {
                if( !m_running )
                    return;

                m_def.m_blend = aMm;
                shapeChanged( true, !aFinal );

                if( aFinal )
                    keepSettings();
            };

    events.m_shapeChanged =
            [this, panel]()
            {
                const int k = m_editor.Selected();

                if( !m_running || k < 0 || k >= (int) m_def.m_shapes.size() )
                    return;

                FIELD_SHAPE shape = m_def.m_shapes[k];
                panel->ReadShape( shape );

                if( shape == m_def.m_shapes[k] )
                    return;

                m_def.m_shapes[k] = shape;
                m_def.Tidy();
                shapeChanged();
            };

    panel->SetEvents( events );
    panel->ShowSettings( m_def.m_settings, board(), m_tool );
    panel->ShowBlend( m_def.m_blend );
}


// ---- Route ----


bool ROUTE_FIELD_TOOL::route()
{
    if( !m_def.Planned() )
    {
        frame()->ShowInfoBarError( _( "Nothing to route: drop a hub or draw a stroke first." ),
                                   true );
        return false;
    }

    if( m_scene && !m_scene->m_why.IsEmpty() )
    {
        frame()->ShowInfoBarError( m_scene->m_why, true );
        return false;
    }

    std::shared_ptr<FIELD_RESULT> result = m_result;

    // The newest plan: waited for when the worker is still on it
    if( m_worker && ( !result || m_asked > result->m_id ) )
    {
        wxBusyCursor busy;
        result = m_worker->Wait( m_asked );
    }

    // Only a cold plan is committed: a warm one (a drag's step) is planned again in full
    if( result && result->Ok() && result->m_id == m_asked && result->m_warm )
    {
        wxBusyCursor busy;
        submit( false );
        result = m_worker->Wait( m_asked );
    }

    if( !result || !result->Ok() || result->m_id != m_asked || result->m_warm )
    {
        frame()->ShowInfoBarError( result && !result->Ok()
                                           ? wxString::Format( _( "The planner stopped: %s" ),
                                                               wxString::FromUTF8( result->m_error ) )
                                           : wxString( _( "No plan to commit yet." ) ),
                                   true );
        return false;
    }

    planned( result );

    // The self-check: a net counts only the joins its copper really makes
    fp::Plan plan = result->m_plan;
    const int unjoined = FieldSelfCheck( plan, *result->m_scene );

    const FIELD_METERS       meters = FieldMeters( plan, *result->m_scene, board(),
                                                   &result->m_shapes );
    std::vector<BOARD_ITEM*> made = FieldMakeCopper( plan, *result->m_scene, board() );
    PCB_ROUTE_FIELD*         field = boardField();

    // The power layer's regions: the field's own zones (a previous Route's replaced with its
    // copper), in the same commit
    const std::vector<ZONE*> regions = FieldRegionZones( plan, board(),
                                                         field ? field->CopperIds()
                                                               : std::set<KIID>(),
                                                         result->m_scene->m_scene.rules.clearance );

    for( ZONE* zone : regions )
        made.push_back( zone );
    BOARD_COMMIT             commit( this );

    // The old copper comes back into view before it goes (the commit takes it off the view)
    hideCopper( false );

    if( field )
    {
        commit.Modify( field );

        for( BOARD_ITEM* old : field->Built() )
        {
            field->RemoveItem( old );
            commit.Remove( old );
        }
    }
    else
    {
        field = new PCB_ROUTE_FIELD( board() );
        field->SetName( wxS( "Field" ) );
        commit.Add( field );
    }

    char digest[24];
    snprintf( digest, sizeof digest, "%016llx", (unsigned long long) plan.digest );

    field->SetDef( m_def );

    for( BOARD_ITEM* item : made )
    {
        commit.Add( item );
        field->AddItem( item );
    }

    // The plan is the moved board's: the parts it moved go in the same commit as the copper
    // (one undo puts them back together), before the field takes the board's signature
    const std::vector<FOOTPRINT*> moved = FieldApplyMoves( board(), plan.moves, &commit );

    // A plane the board has no zone for (the power plane, or a ground never poured): a zone over
    // the board in the same commit (one undo takes it back with the copper); fill to see it
    const std::vector<ZONE*> zones = FieldPlaneZones( plan, board(),
                                                       result->m_scene->m_scene.rules.clearance );

    for( ZONE* zone : zones )
        commit.Add( zone );

    field->TakeBuilt( meters, digest, board() );
    commit.Push( _( "Route Field" ) );
    keepSettings();

    // Still editing: the new copper hides behind the overlay too; parts moved: the board the
    // next plan starts from is the moved one
    if( moved.empty() )
        hideCopper( true );
    else
        sceneChanged();

    wxString words = wxString::Format( _( "Route Field: %d of %d connections, %d tracks and %d "
                                          "vias on the board." ),
                                       meters.m_connections, meters.m_needed, meters.m_tracks,
                                       meters.m_vias );

    if( unjoined > 0 )
    {
        words += wxString::Format( _( "  %d planned connections not counted: their copper does "
                                      "not join." ),
                                   unjoined );
    }

    for( const FIELD_METERS::MOVED& mv : meters.m_moves )
        words += wxS( "  " ) + mv.m_words + wxS( "." );

    for( const FIELD_METERS::PLANE& pl : meters.m_planes )
    {
        if( pl.m_region )
        {
            words += wxString::Format( _( "  %s region of %s: %d of %d pads, %.0f mm2." ),
                                       pl.m_net, pl.m_layer, pl.m_pads - pl.m_unjoined, pl.m_pads,
                                       pl.m_area );
        }
        else
        {
            words += wxString::Format( _( "  %s plane %s: %d of %d pads." ), pl.m_net,
                                       pl.m_layer, pl.m_pads - pl.m_unjoined, pl.m_pads );
        }

        if( pl.m_pieces > 1 )
            words += wxString::Format( _( "  It is in %d pieces once filled." ), pl.m_pieces );
    }

    for( const FIELD_METERS::TRACKED& t : meters.m_railsAsTracks )
        words += wxString::Format( _( "  %s routed as tracks: no joined region." ), t.m_net );

    if( !meters.m_wideRails.IsEmpty() )
        words += wxS( "  " ) + meters.m_wideRails + wxS( "." );

    for( const ZONE* zone : zones )
    {
        words += wxString::Format( _( "  Added a %s zone on %s (fill zones to see it)." ),
                                   zone->GetNetname(), board()->GetLayerName( zone->GetLayer() ) );
    }

    if( !regions.empty() )
    {
        words += wxString::Format( _( "  %d region zones on the power layer (fill zones to see "
                                      "them)." ),
                                   (int) regions.size() );
    }

    frame()->ShowInfoBarMsg( words, true );
    return true;
}


// ---- The loop ----


int ROUTE_FIELD_TOOL::run( PCB_ROUTE_FIELD* aField )
{
    if( m_running )
        return 0;

    PCB_EDIT_FRAME* ef = editFrame();

    if( !ef )
        return 0;

    m_running = true;
    m_alive = std::make_shared<int>( 0 );

    // The selection as it is now: the nets a band can be made of (the tool's clicks draw, so
    // nothing is selected while it runs)
    m_picked = selectedNets();
    m_note.clear();
    m_toolMgr->RunAction( ACTIONS::selectionClear );

    TOOL_EVENT         originalEvent = PCB_ACTIONS::routeField.MakeEvent();
    SCOPED_TOOL_PUSHER pusher( ef, originalEvent );
    KIGFX::VIEW_CONTROLS* controls = getViewControls();

    Activate();
    controls->ShowCursor( true );
    controls->ForceCursorPosition( false );
    ef->GetCanvas()->SetCurrentCursor( KICURSOR::PENCIL );

    // The field as it was routed, or what was drawn last on this board; a new field starts
    // from the settings the project kept
    if( aField )
    {
        m_def = aField->Def();
        FieldMigrate( m_def, board() );
    }
    else if( m_def.m_shapes.empty() )
    {
        if( FIELD_PROJECT_SETTINGS* kept = projectSettings(); kept && !kept->Empty() )
            kept->ApplyTo( m_def );
    }

    m_editor.Clear();
    m_editor.Select( m_def.m_shapes.empty() ? -1 : 0 );
    m_tool = m_def.Planned() && m_def.Planned()->m_kind == FIELD_SHAPE::KIND::STROKE ? 1 : 0;
    m_result.reset();
    m_meters.reset();
    m_hover.reset();

    // The worker: its results reach the tool on the UI thread
    m_worker = std::make_unique<FIELD_WORKER>();
    std::weak_ptr<int> alive = m_alive;

    m_worker->SetDone(
            [this, alive, ef]( std::shared_ptr<FIELD_RESULT> aResult )
            {
                ef->CallAfter(
                        [this, alive, aResult]()
                        {
                            if( alive.lock() )
                                planned( aResult );
                        } );
            } );

    // A cold plan's stages as they pass (the budget is the field's: Budget in the pane)
    m_worker->SetProgress(
            [this, alive, ef]( const std::string& aStage, int aLanded, int aOf )
            {
                const wxString words = wxString::Format( _( "Planning: %s, %d of %d connections "
                                                            "so far..." ),
                                                         wxString::FromUTF8( aStage ), aLanded,
                                                         aOf );
                ef->CallAfter(
                        [this, alive, words]()
                        {
                            if( alive.lock() && m_running )
                            {
                                m_progress = words;
                                updatePanel();
                            }
                        } );
            } );

    m_overlay = std::make_unique<FIELD_OVERLAY>();
    view()->Add( m_overlay.get() );

    ef->ShowFieldPanel( true );
    connectPanel();
    sceneChanged();

    auto reach = [&]() { return KiROUND( view()->ToWorld( 8.0 ) ); };

    auto handleAt = [&]( const VECTOR2I& aPos ) { return m_editor.HitHandle( aPos, reach() ); };

    auto setTool =
            [&]( int aTool )
            {
                m_tool = aTool;

                if( ef->GetFieldPanel() )
                    ef->GetFieldPanel()->ShowSettings( m_def.m_settings, board(), m_tool );

                updatePanel();
            };

    auto finishPen =
            [&]( const VECTOR2I& aAt )
            {
                (void) aAt;
                m_editor.PenFinish();
                shapeChanged();
            };

    auto select =
            [&]( int aShape )
            {
                m_editor.Select( aShape );
                updateOverlay();
                showShape();
            };

    while( TOOL_EVENT* evt = Wait() )
    {
        ef->GetCanvas()->SetCurrentCursor( KICURSOR::PENCIL );
        m_editor.SetReach( reach() );

        const VECTOR2I pos = evt->HasPosition() ? VECTOR2I( evt->Position() )
                                                : VECTOR2I( controls->GetCursorPosition() );

        if( evt->IsCancelInteractive() )
        {
            // A stroke being drawn ends first (kept when it has two points); then the
            // selection; then the tool
            if( m_editor.Drawing() )
            {
                finishPen( pos );
                continue;
            }

            if( m_editor.Selected() >= 0 )
            {
                select( -1 );
                continue;
            }

            break;
        }
        else if( evt->IsActivate() )
        {
            if( evt->IsMoveTool() || evt->IsEditorTool() )
                ef->PushTool( originalEvent );

            break;
        }
        else if( evt->IsAction( &ACT_FieldRoute ) )
        {
            if( m_editor.Drawing() )
                finishPen( pos );

            route();
            updatePanel();
        }
        else if( evt->Action() == TA_UNDO_REDO_POST || evt->Action() == TA_MODEL_CHANGE )
        {
            // Parts moved, nets changed, the field committed or undone: plan from the board now
            sceneChanged();
            evt->SetPassEvent();
        }
        else if( evt->IsMotion() )
        {
            std::optional<std::pair<int, int>> hover = m_editor.Drawing() ? std::nullopt
                                                                           : handleAt( pos );

            if( m_editor.Drawing() )
            {
                m_editor.PenHover( pos );
                updateOverlay();
            }
            else if( hover != m_hover )
            {
                m_hover = hover;
                updateOverlay();
            }
        }
        else if( evt->IsDrag( BUT_LEFT ) && !m_editor.Drawing() )
        {
            m_note.clear();

            const VECTOR2I                     origin( evt->DragOrigin() );
            std::optional<std::pair<int, int>> grab = handleAt( origin );
            const int whole = grab ? -1 : m_editor.HitShape( origin, reach() );

            if( !grab && whole < 0 )
            {
                evt->SetPassEvent();
                continue;
            }

            // Dragging a handle (or a whole stroke): the lanes and hops follow at once, a warm
            // plan at every move
            const FIELD_DEF before = m_def;
            bool            cancelled = false;
            VECTOR2I        last = origin;

            m_hover = grab;
            select( grab ? grab->first : whole );

            while( TOOL_EVENT* drag = Wait() )
            {
                const VECTOR2I at = drag->HasPosition() ? VECTOR2I( drag->Position() )
                                                        : VECTOR2I( controls->GetCursorPosition() );

                if( drag->IsCancelInteractive() || drag->IsActivate() )
                {
                    cancelled = true;
                    break;
                }
                else if( drag->IsMouseUp( BUT_LEFT ) )
                {
                    if( grab )
                        m_editor.MovePoint( grab->first, grab->second, at, true );
                    else
                        m_editor.MoveShape( whole, at - last );

                    break;
                }
                else if( drag->IsDrag( BUT_LEFT ) || drag->IsMotion() )
                {
                    if( grab )
                        m_editor.MovePoint( grab->first, grab->second, at, false );
                    else
                        m_editor.MoveShape( whole, at - last );

                    last = at;
                    shapeChanged( true, true );
                }
            }

            if( cancelled )
                m_def = before;

            // Let go: the full plan, cold
            shapeChanged();
        }
        else if( evt->IsDblClick( BUT_LEFT ) )
        {
            if( m_editor.Drawing() )
                finishPen( pos );
        }
        else if( evt->IsAction( &ACTIONS::cursorClick ) )
        {
            // Enter: ends the stroke being drawn, else routes
            if( m_editor.Drawing() )
                finishPen( pos );
            else
                route();
        }
        else if( evt->IsClick( BUT_LEFT ) )
        {
            m_note.clear();

            if( m_editor.Drawing() )
            {
                m_editor.PenClick( pos );
                shapeChanged( false );
                continue;
            }

            // A click on a shape selects it (in pen mode a hub's handle starts a tail)
            const int hit = m_editor.HitShape( pos, reach() );

            if( hit >= 0 && !( m_tool == 1 && m_editor.HubAt( pos ) >= 0 ) )
            {
                select( hit );
                continue;
            }

            if( m_tool == 0 )
            {
                m_editor.DropHub( pos );
                shapeChanged();
            }
            else
            {
                // The first click on a hub's handle starts a tail
                m_editor.PenClick( pos );
                m_editor.PenHover( pos );
                shapeChanged( false );
            }
        }
        else if( evt->IsAction( &ACTIONS::cursorDblClick ) || evt->IsAction( &ACTIONS::finishInteractive ) )
        {
            if( m_editor.Drawing() )
                finishPen( pos );
            else
                route();
        }
        else if( evt->IsAction( &ACTIONS::doDelete ) || evt->IsAction( &ACTIONS::deleteLastPoint ) )
        {
            if( m_editor.Drawing() )
            {
                m_editor.PenBack();
            }
            else if( m_hover )
            {
                m_editor.DeletePoint( m_hover->first, m_hover->second );
                m_hover.reset();
            }
            else if( evt->IsAction( &ACTIONS::doDelete ) && m_editor.Selected() >= 0 )
            {
                m_editor.DeleteShape( m_editor.Selected() );
            }

            shapeChanged();
        }
        else if( evt->IsKeyPressed() )
        {
            const int key = evt->KeyCode();

            if( key == KEY_HUB || key == std::tolower( KEY_HUB ) )
            {
                setTool( 0 );
            }
            else if( key == KEY_PEN || key == std::tolower( KEY_PEN ) )
            {
                setTool( 1 );
            }
            else if( key == KEY_ROUND || key == std::tolower( KEY_ROUND ) )
            {
                // The end under the cursor, else both ends of the selected stroke
                int shape = m_editor.Selected();
                int end = -1;

                if( m_hover && !m_def.m_shapes[m_hover->first].IsHub() )
                {
                    const int last = (int) m_def.m_shapes[m_hover->first].m_points.size() - 1;

                    if( m_hover->second == 0 || m_hover->second == last )
                    {
                        shape = m_hover->first;
                        end = m_hover->second == 0 ? 0 : 1;
                    }
                }

                if( m_editor.ToggleRound( shape, end ) )
                {
                    m_editor.Select( shape );
                    shapeChanged();
                }
            }
            else if( key == KEY_BAND || key == std::tolower( KEY_BAND ) )
            {
                bandKey( pos, evt->Modifier( MD_SHIFT ) != 0 );
            }
            else if( key == WXK_RETURN || key == WXK_NUMPAD_ENTER )
            {
                if( m_editor.Drawing() )
                    finishPen( pos );
                else
                    route();
            }
            else
            {
                evt->SetPassEvent();
            }
        }
        else if( evt->IsClick( BUT_RIGHT ) )
        {
            evt->SetPassEvent();
        }
        else
        {
            evt->SetPassEvent();
        }
    }

    // Leaving: a stroke being drawn ends, the copper shows again, the overlay and pane go,
    // the worker stops (a plan in progress finishes first)
    if( m_editor.Drawing() )
        m_editor.PenFinish();

    m_running = false;
    m_alive.reset();
    m_worker.reset();
    hideCopper( false );
    view()->Remove( m_overlay.get() );
    m_overlay.reset();
    ef->ShowFieldPanel( false );
    ef->GetCanvas()->Refresh();
    return 0;
}


void ROUTE_FIELD_TOOL::setTransitions()
{
    Go( &ROUTE_FIELD_TOOL::Start, PCB_ACTIONS::routeField.MakeEvent() );
    Go( &ROUTE_FIELD_TOOL::EditField, ACT_EditField.MakeEvent() );
}
