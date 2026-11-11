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

#include <board.h>
#include <board_commit.h>
#include <footprint.h>
#include <pad.h>
#include <pcb_edit_frame.h>
#include <pcb_painter.h>
#include <tool/actions.h>
#include <tool/tool_manager.h>
#include <tools/pcb_actions.h>
#include <view/view.h>
#include <view/view_controls.h>
#include <widgets/wx_infobar.h>
#include <wx/utils.h>

#include <generators/pcb_route_field.h>

#include "field_overlay.h"
#include "field_panel.h"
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
        m_scene.reset();
        m_result.reset();
        m_meters.reset();
    }
}


PCB_EDIT_FRAME* ROUTE_FIELD_TOOL::editFrame() const
{
    return dynamic_cast<PCB_EDIT_FRAME*>( frame() );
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


// ---- Planning ----


void ROUTE_FIELD_TOOL::sceneChanged()
{
    PCB_ROUTE_FIELD* field = boardField();
    auto             scene = std::make_shared<FIELD_SCENE>();

    m_def.FollowSnaps( board() );

    FieldBuildScene( board(), m_def, field ? field->CopperIds() : std::set<KIID>(), *scene );
    m_scene = scene;
    shapeChanged();
}


void ROUTE_FIELD_TOOL::shapeChanged()
{
    m_families = FIELD_FAMILIES();

    fp::ChartSpec chart;

    if( m_scene && m_scene->m_layers.Ok() && FieldChart( m_def, chart ) )
    {
        const fp::Rules& r = m_scene->m_scene.rules;
        m_families = FieldFamilies( chart, board()->GetBoardEdgesBoundingBox(),
                                    r.track + r.clearance );
    }

    submit();
    updateOverlay();
    updatePanel();
}


void ROUTE_FIELD_TOOL::submit()
{
    if( !m_scene || !m_worker )
        return;

    // The chart as the definition has it now (the scene was built with the shape then)
    fp::ChartSpec chart;
    wxString      why;

    if( !FieldChart( m_def, chart, &why ) )
        return;

    // A scene whose shape was missing when it was built: build it again (cheap)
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

    m_asked = m_worker->Submit( m_scene, chart );
}


void ROUTE_FIELD_TOOL::planned( std::shared_ptr<FIELD_RESULT> aResult )
{
    if( !m_running || !aResult )
        return;

    // Results come in order; an older one than shown is dropped
    if( m_result && aResult->m_id < m_result->m_id )
        return;

    m_result = aResult;

    if( aResult->Ok() )
        m_meters = FieldMeters( aResult->m_plan, *aResult->m_scene, board() );
    else
        m_meters.reset();

    updateOverlay();
    updatePanel();
}


// ---- Showing ----


void ROUTE_FIELD_TOOL::updateOverlay()
{
    if( !m_overlay )
        return;

    FIELD_OVERLAY& o = *m_overlay;

    o.m_lanes = m_families.m_lanes;
    o.m_hops = m_families.m_hops;
    o.m_shape = m_families.m_shape;
    o.m_polyline.clear();
    o.m_handles.clear();
    o.m_rubber.reset();

    if( m_scene && m_scene->m_layers.Ok() )
    {
        o.m_laneLayer = m_scene->m_layers.m_layer[FIELD_LANE];
        o.m_hopLayer = m_scene->m_layers.m_layer[FIELD_HOP];
    }

    for( int s = 0; s < (int) m_def.m_shapes.size(); s++ )
    {
        const FIELD_SHAPE& shape = m_def.m_shapes[s];

        if( shape.m_kind == FIELD_SHAPE::KIND::STROKE )
            o.m_polyline = shape.m_points;

        for( int i = 0; i < (int) shape.m_points.size(); i++ )
        {
            FIELD_OVERLAY::HANDLE h;
            h.m_pos = shape.m_points[i];
            h.m_snapped = shape.m_snaps.count( i ) > 0;
            h.m_hover = m_hover && m_hover->first == s && m_hover->second == i;
            o.m_handles.push_back( h );
        }
    }

    if( m_editor.Drawing() )
        o.m_rubber = m_editor.Hover();

    // The plan come back: its copper, dots and problem pads
    o.m_copper.clear();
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

    // The words by the shape
    o.m_label.clear();

    if( const FIELD_SHAPE* shape = m_def.Planned() )
    {
        o.m_labelPos = shape->m_points.front();

        if( m_scene && !m_scene->m_why.IsEmpty() )
            o.m_label = m_scene->m_why;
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

    if( m_scene && !m_scene->m_why.IsEmpty() )
        status = m_scene->m_why;
    else if( !m_def.Planned() )
        status = m_tool == 0 ? _( "Click a part or empty space to drop a hub." )
                             : _( "Click points for a stroke; double-click or Enter ends it." );
    else if( m_result && !m_result->Ok() )
        status = wxString::Format( _( "The planner stopped: %s" ),
                                   wxString::FromUTF8( m_result->m_error ) );
    else if( m_worker && ( !m_result || m_asked > m_result->m_id ) )
        status = _( "Planning..." );
    else
        status = _( "Planned.  Enter or Route puts it on the board." );

    ef->GetFieldPanel()->ShowMeters( m_meters ? &*m_meters : nullptr, m_scene.get(), status );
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
                m_beforePen.reset();
                m_hover.reset();
                m_result.reset();
                m_meters.reset();
                shapeChanged();
            };

    events.m_zoomTo = [this]( const BOX2I& aBox ) { zoomTo( aBox ); };

    panel->SetEvents( events );
    panel->ShowSettings( m_def.m_settings, board(), m_tool );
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

    if( !result || !result->Ok() || result->m_id != m_asked )
    {
        frame()->ShowInfoBarError( result && !result->Ok()
                                           ? wxString::Format( _( "The planner stopped: %s" ),
                                                               wxString::FromUTF8( result->m_error ) )
                                           : wxString( _( "No plan to commit yet." ) ),
                                   true );
        return false;
    }

    planned( result );

    const FIELD_METERS       meters = FieldMeters( result->m_plan, *result->m_scene, board() );
    std::vector<BOARD_ITEM*> made = FieldMakeCopper( result->m_plan, *result->m_scene, board() );
    PCB_ROUTE_FIELD*         field = boardField();
    BOARD_COMMIT             commit( this );

    if( field )
    {
        commit.Modify( field );

        for( BOARD_ITEM* old : field->Copper() )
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
    snprintf( digest, sizeof digest, "%016llx", (unsigned long long) result->m_plan.digest );

    field->SetDef( m_def );

    for( BOARD_ITEM* item : made )
    {
        commit.Add( item );
        field->AddItem( item );
    }

    field->TakeBuilt( meters, digest, board() );
    commit.Push( _( "Route Field" ) );

    frame()->ShowInfoBarMsg( wxString::Format( _( "Route Field: %d of %d connections, %d tracks "
                                                  "and %d vias on the board." ),
                                               meters.m_connections, meters.m_needed,
                                               meters.m_tracks, meters.m_vias ),
                             true );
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
    m_toolMgr->RunAction( ACTIONS::selectionClear );

    TOOL_EVENT         originalEvent = PCB_ACTIONS::routeField.MakeEvent();
    SCOPED_TOOL_PUSHER pusher( ef, originalEvent );
    KIGFX::VIEW_CONTROLS* controls = getViewControls();

    Activate();
    controls->ShowCursor( true );
    controls->ForceCursorPosition( false );
    ef->GetCanvas()->SetCurrentCursor( KICURSOR::PENCIL );

    // The field as it was routed, or what was drawn last on this board
    if( aField )
        m_def = aField->Def();

    m_tool = m_def.Planned() && m_def.Planned()->m_kind == FIELD_SHAPE::KIND::STROKE ? 1 : 0;
    m_result.reset();
    m_meters.reset();
    m_hover.reset();
    m_beforePen.reset();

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

    m_overlay = std::make_unique<FIELD_OVERLAY>();
    view()->Add( m_overlay.get() );

    ef->ShowFieldPanel( true );
    connectPanel();
    sceneChanged();

    auto footprintAt = [&]( const VECTOR2I& aPos ) { return FieldFootprintAt( board(), aPos ); };

    auto handleAt =
            [&]( const VECTOR2I& aPos )
            {
                return m_editor.HitHandle( aPos, KiROUND( view()->ToWorld( 8.0 ) ) );
            };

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
                if( !m_editor.PenFinish( footprintAt( aAt ) ) && m_beforePen )
                    m_def = *m_beforePen;

                m_beforePen.reset();
                shapeChanged();
            };

    while( TOOL_EVENT* evt = Wait() )
    {
        ef->GetCanvas()->SetCurrentCursor( KICURSOR::PENCIL );

        const VECTOR2I pos = evt->HasPosition() ? VECTOR2I( evt->Position() )
                                                : VECTOR2I( controls->GetCursorPosition() );

        if( evt->IsCancelInteractive() )
        {
            // A stroke being drawn ends first (kept when it has two points); then the tool
            if( m_editor.Drawing() )
            {
                finishPen( pos );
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
            std::optional<std::pair<int, int>> grab = handleAt( VECTOR2I( evt->DragOrigin() ) );

            if( !grab )
            {
                evt->SetPassEvent();
                continue;
            }

            // Dragging a handle: the lanes and hops follow at once, a plan at every move
            const FIELD_DEF before = m_def;
            bool            cancelled = false;

            m_hover = grab;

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
                    m_editor.MovePoint( grab->first, grab->second, at, footprintAt( at ) );
                    break;
                }
                else if( drag->IsDrag( BUT_LEFT ) || drag->IsMotion() )
                {
                    m_editor.MovePoint( grab->first, grab->second, at, nullptr );
                    shapeChanged();
                }
            }

            if( cancelled )
                m_def = before;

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
            if( m_tool == 0 )
            {
                if( handleAt( pos ) )
                    continue;

                m_editor.DropHub( pos, footprintAt( pos ) );
                shapeChanged();
            }
            else
            {
                if( !m_editor.Drawing() )
                    m_beforePen = m_def;

                // The first click on a part snaps that end to it
                m_editor.PenClick( pos, m_editor.Drawing() ? nullptr : footprintAt( pos ) );
                shapeChanged();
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
                FIELD_SHAPE& stroke = m_def.m_shapes.front();

                if( stroke.m_points.size() > 1 )
                    stroke.m_points.pop_back();
            }
            else if( m_hover )
            {
                m_editor.DeletePoint( m_hover->first, m_hover->second );
                m_hover.reset();
            }

            shapeChanged();
        }
        else if( evt->IsKeyPressed() )
        {
            const int key = evt->KeyCode();

            if( key == 'H' || key == 'h' )
                setTool( 0 );
            else if( key == 'P' || key == 'p' )
                setTool( 1 );
            else if( key == WXK_RETURN || key == WXK_NUMPAD_ENTER )
            {
                if( m_editor.Drawing() )
                    finishPen( pos );
                else
                    route();
            }
            else
                evt->SetPassEvent();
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

    // Leaving: the overlay and pane go, the worker stops (a plan in progress finishes first)
    m_running = false;
    m_alive.reset();
    m_worker.reset();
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
