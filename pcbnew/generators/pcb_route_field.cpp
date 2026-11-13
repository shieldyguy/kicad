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

#include "pcb_route_field.h"

#include <algorithm>
#include <sstream>

#include <nlohmann/json.hpp>

#include <board.h>
#include <board_commit.h>
#include <footprint.h>
#include <generators_mgr.h>
#include <pad.h>
#include <pcb_base_edit_frame.h>
#include <pcb_track.h>
#include <properties/property.h>
#include <properties/property_mgr.h>
#include <tool/tool_manager.h>
#include <tools/generator_tool.h>
#include <trigo.h>
#include <zone.h>
#include <widgets/msgpanel.h>
#include <wx/utils.h>

#include <generators/pcb_braid.h>
#include <router/field_scene.h>
#include <router/field_worker.h>


const wxString PCB_ROUTE_FIELD::DISPLAY_NAME = _HKI( "Route Field" );
const wxString PCB_ROUTE_FIELD::GENERATOR_TYPE = wxS( "route_field" );
const wxString PCB_ROUTE_FIELD::FILE_PROPERTY = wxS( "kicad_route_field" );


using json = nlohmann::json;


PCB_ROUTE_FIELD::PCB_ROUTE_FIELD( BOARD_ITEM* aParent ) :
        PCB_GENERATOR( aParent, F_Cu )
{
    m_generatorType = GENERATOR_TYPE;
    m_name = DISPLAY_NAME;
}


wxString PCB_ROUTE_FIELD::GetItemDescription( UNITS_PROVIDER* aUnitsProvider, bool aFull ) const
{
    if( NeedsAttention() )
        return wxString::Format( _( "Route Field %s (needs attention)" ), GetName() );

    return wxString::Format( _( "Route Field %s" ), GetName() );
}


wxString PCB_ROUTE_FIELD::GetStatusText() const
{
    if( NeedsAttention() )
        return wxString::Format( _( "Needs attention: %s" ), m_attention );

    return _( "OK" );
}


std::vector<int> PCB_ROUTE_FIELD::ViewGetLayers() const
{
    std::vector<int> layers = { LAYER_ANCHOR };
    LSET             copper = PCB_GROUP::GetLayerSet() & LSET::AllCuMask();

    if( const BOARD* board = GetBoard() )
        copper &= board->GetEnabledLayers();

    for( PCB_LAYER_ID layer : copper.Seq() )
        layers.push_back( layer );

    return layers;
}


bool PCB_ROUTE_FIELD::HitTest( const VECTOR2I& aPosition, int aAccuracy ) const
{
    for( BOARD_ITEM* item : GetBoardItems() )
    {
        if( item->HitTest( aPosition, aAccuracy ) )
            return true;
    }

    return false;
}


bool PCB_ROUTE_FIELD::HitTest( const BOX2I& aRect, bool aContained, int aAccuracy ) const
{
    bool anyItems = false;

    for( BOARD_ITEM* item : GetBoardItems() )
    {
        anyItems = true;

        if( aContained )
        {
            if( !item->HitTest( aRect, true, aAccuracy ) )
                return false;
        }
        else if( item->HitTest( aRect, false, aAccuracy ) )
        {
            return true;
        }
    }

    return anyItems && aContained;
}


bool PCB_ROUTE_FIELD::HitTest( const SHAPE_LINE_CHAIN& aPoly, bool aContained ) const
{
    bool anyItems = false;

    for( BOARD_ITEM* item : GetBoardItems() )
    {
        anyItems = true;

        if( aContained )
        {
            if( !item->HitTest( aPoly, true ) )
                return false;
        }
        else if( item->HitTest( aPoly, false ) )
        {
            return true;
        }
    }

    return anyItems && aContained;
}


void PCB_ROUTE_FIELD::transformPoints( const std::function<void( VECTOR2I& )>& aTransform )
{
    for( FIELD_SHAPE& shape : m_def.m_shapes )
    {
        for( VECTOR2I& p : shape.m_points )
            aTransform( p );
    }

    // The copper no longer meets the pads it was planned for: the next check plans again
    m_builtSignature.clear();
    m_triedSignature.clear();
}


void PCB_ROUTE_FIELD::Move( const VECTOR2I& aMoveVector )
{
    transformPoints( [&]( VECTOR2I& p ) { p += aMoveVector; } );
    PCB_GENERATOR::Move( aMoveVector );
}


void PCB_ROUTE_FIELD::Rotate( const VECTOR2I& aRotCentre, const EDA_ANGLE& aAngle )
{
    transformPoints( [&]( VECTOR2I& p ) { RotatePoint( p, aRotCentre, aAngle ); } );
    PCB_GENERATOR::Rotate( aRotCentre, aAngle );
}


void PCB_ROUTE_FIELD::Flip( const VECTOR2I& aCentre, FLIP_DIRECTION aFlipDirection )
{
    transformPoints(
            [&]( VECTOR2I& p )
            {
                if( aFlipDirection == FLIP_DIRECTION::TOP_BOTTOM )
                    MIRROR( p.y, aCentre.y );
                else
                    MIRROR( p.x, aCentre.x );
            } );

    PCB_GENERATOR::Flip( aCentre, aFlipDirection );
}


void PCB_ROUTE_FIELD::Mirror( const VECTOR2I& aCentre, FLIP_DIRECTION aFlipDirection )
{
    transformPoints(
            [&]( VECTOR2I& p )
            {
                if( aFlipDirection == FLIP_DIRECTION::TOP_BOTTOM )
                    MIRROR( p.y, aCentre.y );
                else
                    MIRROR( p.x, aCentre.x );
            } );

    PCB_GENERATOR::Mirror( aCentre, aFlipDirection );
}


// ---- The description ----


std::vector<BOARD_ITEM*> PCB_ROUTE_FIELD::Copper() const
{
    std::vector<BOARD_ITEM*> items;

    for( EDA_ITEM* item : m_items )
    {
        if( item->Type() == PCB_TRACE_T || item->Type() == PCB_ARC_T || item->Type() == PCB_VIA_T )
            items.push_back( static_cast<BOARD_ITEM*>( item ) );
    }

    return items;
}


std::vector<BOARD_ITEM*> PCB_ROUTE_FIELD::Regions() const
{
    std::vector<BOARD_ITEM*> items;

    for( EDA_ITEM* item : m_items )
    {
        if( item->Type() == PCB_ZONE_T )
            items.push_back( static_cast<BOARD_ITEM*>( item ) );
    }

    return items;
}


std::vector<BOARD_ITEM*> PCB_ROUTE_FIELD::Built() const
{
    std::vector<BOARD_ITEM*> items = Copper();

    for( BOARD_ITEM* zone : Regions() )
        items.push_back( zone );

    return items;
}


std::set<KIID> PCB_ROUTE_FIELD::CopperIds() const
{
    std::set<KIID> ids;

    for( BOARD_ITEM* item : Built() )
        ids.insert( item->m_Uuid );

    return ids;
}


std::string PCB_ROUTE_FIELD::CopperDigest( const std::vector<BOARD_ITEM*>& aItems )
{
    std::string digest = PCB_BRAID::CopperDigest( aItems );

    // The regions: net, layer, priority and outline, sorted
    std::vector<std::string> zones;

    for( const BOARD_ITEM* item : aItems )
    {
        if( item->Type() != PCB_ZONE_T )
            continue;

        const ZONE*        zone = static_cast<const ZONE*>( item );
        std::ostringstream line;

        line << "zone " << zone->GetNetname().ToStdString() << ' ' << zone->GetLayer() << ' '
             << zone->GetAssignedPriority();

        for( auto it = zone->CIterateWithHoles(); it; it++ )
            line << ' ' << it->x << ',' << it->y;

        zones.push_back( line.str() );
    }

    std::sort( zones.begin(), zones.end() );

    for( const std::string& z : zones )
        digest += '\n' + z;

    return digest;
}


void PCB_ROUTE_FIELD::TakeBuilt( const FIELD_METERS& aMeters, const std::string& aDigest,
                                 BOARD* aBoard )
{
    m_connections = aMeters.m_connections;
    m_needed = aMeters.m_needed;
    m_leftOut = (int) ( aMeters.m_leftOut.size() + aMeters.m_stuckPads.size() );
    m_digest = aDigest;
    m_attention.clear();
    m_triedSignature.clear();
    m_builtSignature = aBoard ? Signature( aBoard ) : std::string();
}


bool PCB_ROUTE_FIELD::PrepareReplan( BOARD* aBoard, FIELD_REPLAN& aOut, wxString& aWhy ) const
{
    aOut = FIELD_REPLAN();
    aOut.m_def = m_def;
    FieldMigrate( aOut.m_def, aBoard );
    aOut.m_signature = Signature( aBoard );
    aOut.m_scene = std::make_shared<FIELD_SCENE>();

    // Planned again because the board changed: no part is moved (only Route moves parts, where
    // the person sees it and one undo puts them back)
    FIELD_DEF planned = aOut.m_def;
    planned.m_settings.m_moveParts = false;

    if( !FieldBuildScene( aBoard, planned, CopperIds(), *aOut.m_scene ) )
    {
        aWhy = aOut.m_scene->m_why;
        return false;
    }

    return true;
}


bool PCB_ROUTE_FIELD::TakeReplan( BOARD* aBoard, const FIELD_REPLAN& aPrep,
                                  const FIELD_RESULT& aResult, std::vector<BOARD_ITEM*>& aNew,
                                  wxString& aWhy )
{
    if( !aResult.Ok() )
    {
        aWhy = wxString::Format( _( "the planner stopped: %s" ),
                                 wxString::FromUTF8( aResult.m_error ) );
        return false;
    }

    // The self-check: a net counts only the joins its copper really makes
    fp::Plan plan = aResult.m_plan;
    FieldSelfCheck( plan, *aPrep.m_scene );

    FIELD_METERS meters = FieldMeters( plan, *aPrep.m_scene, aBoard, &aResult.m_shapes );

    if( !Copper().empty() && FieldPlanWorse( meters, m_connections, m_needed, m_leftOut ) )
    {
        aWhy = wxString::Format( _( "planned again it would be worse: %d of %d connections, %d "
                                    "left out (it had %d of %d, %d)" ),
                                 meters.m_connections, meters.m_needed,
                                 (int) ( meters.m_leftOut.size() + meters.m_stuckPads.size() ),
                                 m_connections, m_needed, m_leftOut );
        return false;
    }

    aNew = FieldMakeCopper( plan, *aPrep.m_scene, aBoard );

    for( ZONE* zone : FieldRegionZones( plan, aBoard, CopperIds(),
                                            aPrep.m_scene->m_scene.rules.clearance ) )
        aNew.push_back( zone );

    char digest[24];
    snprintf( digest, sizeof digest, "%016llx", (unsigned long long) plan.digest );

    m_def = aPrep.m_def;
    TakeBuilt( meters, digest, aBoard );
    return true;
}


bool PCB_ROUTE_FIELD::Replan( BOARD* aBoard, std::vector<BOARD_ITEM*>& aNew, wxString& aWhy )
{
    FIELD_REPLAN prep;

    if( !PrepareReplan( aBoard, prep, aWhy ) )
        return false;

    std::unique_ptr<fp::Planner>  planner;
    std::string                   key;
    std::shared_ptr<FIELD_RESULT> result = FIELD_WORKER::PlanNow( prep.m_scene,
                                                                  prep.m_scene->m_shapes,
                                                                  planner, key );

    return TakeReplan( aBoard, prep, *result, aNew, aWhy );
}


// ---- Planning again off the UI thread ----


FIELD_REPLANNER::FIELD_REPLANNER() = default;


FIELD_REPLANNER::~FIELD_REPLANNER()
{
    m_done = nullptr;

    // Each worker joins its thread (a plan in progress finishes first)
    for( auto& [id, job] : m_jobs )
    {
        if( job.m_worker )
            job.m_worker->SetDone( nullptr );
    }

    m_jobs.clear();
}


bool FIELD_REPLANNER::Request( BOARD* aBoard, PCB_ROUTE_FIELD* aField, wxString& aWhy )
{
    FIELD_REPLAN prep;

    if( !aField->PrepareReplan( aBoard, prep, aWhy ) )
        return false;

    const KIID id = aField->m_Uuid;
    JOB&       job = m_jobs[id];

    if( !job.m_worker )
    {
        job.m_worker = std::make_unique<FIELD_WORKER>();
        job.m_worker->SetDone(
                [this, id]( std::shared_ptr<FIELD_RESULT> )
                {
                    if( m_done )
                        m_done( id );
                } );
    }

    job.m_prep = prep;
    job.m_asked = job.m_worker->Submit( prep.m_scene, prep.m_scene->m_shapes );
    return true;
}


bool FIELD_REPLANNER::Pending( const KIID& aField ) const
{
    auto it = m_jobs.find( aField );
    return it != m_jobs.end() && it->second.m_worker && it->second.m_worker->Busy();
}


void FIELD_REPLANNER::Wait( const KIID& aField )
{
    auto it = m_jobs.find( aField );

    if( it != m_jobs.end() && it->second.m_worker )
        it->second.m_worker->Wait( it->second.m_asked );
}


bool FIELD_REPLANNER::Fresh( BOARD* aBoard, const PCB_ROUTE_FIELD* aField ) const
{
    auto it = m_jobs.find( aField->m_Uuid );

    if( it == m_jobs.end() || !it->second.m_worker || it->second.m_asked == 0 )
        return false;

    const JOB&                    job = it->second;
    std::shared_ptr<FIELD_RESULT> result = job.m_worker->Latest();

    // Not the newest request's plan (one is on its way), or the board moved on since
    return result && result->m_id == job.m_asked
           && aField->Signature( aBoard ) == job.m_prep.m_signature;
}


bool FIELD_REPLANNER::Take( BOARD* aBoard, PCB_ROUTE_FIELD* aField,
                            std::vector<BOARD_ITEM*>& aNew, wxString& aWhy, bool& aStale )
{
    aStale = !Fresh( aBoard, aField );

    if( aStale )
        return false;

    JOB&                          job = m_jobs.at( aField->m_Uuid );
    std::shared_ptr<FIELD_RESULT> result = job.m_worker->Latest();

    // Taken once
    job.m_asked = 0;
    return aField->TakeReplan( aBoard, job.m_prep, *result, aNew, aWhy );
}


// ---- Changes on the board ----


std::string PCB_ROUTE_FIELD::Signature( BOARD* aBoard ) const
{
    std::ostringstream signature;

    // Every part where it is (the field routes between their pads; its shapes stay put), in an
    // order a save and load keeps
    std::vector<std::string> parts;

    for( FOOTPRINT* fp : aBoard->Footprints() )
    {
        std::ostringstream part;
        part << std::string( fp->GetReference().ToUTF8() ) << '@' << fp->GetPosition().x << ','
             << fp->GetPosition().y << '@' << KiROUND( fp->GetOrientation().AsDegrees() * 1000 )
             << ( fp->IsFlipped() ? "b" : "" );
        parts.push_back( part.str() );
    }

    std::sort( parts.begin(), parts.end() );

    for( const std::string& p : parts )
        signature << p << ';';

    std::vector<std::string> pads;

    for( FOOTPRINT* fp : aBoard->Footprints() )
    {
        for( PAD* pad : fp->Pads() )
        {
            pads.push_back( std::string( fp->GetReference().ToUTF8() ) + '.'
                            + std::string( pad->GetNumber().ToUTF8() ) + '='
                            + std::string( pad->GetNetname().ToUTF8() ) );
        }
    }

    std::sort( pads.begin(), pads.end() );

    for( const std::string& p : pads )
        signature << p << ';';

    return signature.str();
}


bool PCB_ROUTE_FIELD::NeedsReplan( BOARD* aBoard ) const
{
    if( !m_def.Planned() )
        return false;

    const std::string now = Signature( aBoard );

    return now != m_builtSignature && now != m_triedSignature;
}


// ---- The generator tool's calls ----


void PCB_ROUTE_FIELD::EditStart( GENERATOR_TOOL* aTool, BOARD* aBoard, BOARD_COMMIT* aCommit )
{
    if( aCommit )
    {
        if( IsNew() )
            aCommit->Add( this );
        else
            aCommit->Modify( this );
    }

    SetFlags( IN_EDIT );
    m_pending.clear();
    m_pendingValid = false;
}


bool PCB_ROUTE_FIELD::Update( GENERATOR_TOOL* aTool, BOARD* aBoard, BOARD_COMMIT* aCommit )
{
    if( !( GetFlags() & IN_EDIT ) || !aBoard )
        return false;

    const std::string        signature = Signature( aBoard );
    std::vector<BOARD_ITEM*> made;
    wxString                 why;

    // Planning takes up to a couple of seconds on a real board
    wxBusyCursor busy;

    if( !Replan( aBoard, made, why ) )
    {
        m_attention = why;
        m_triedSignature = signature;
        return false;
    }

    // The same copper: nothing to change on the board
    if( CopperDigest( made ) == CopperDigest( Built() ) )
    {
        for( BOARD_ITEM* item : made )
            delete item;

        return true;
    }

    m_pending = std::move( made );
    m_pendingValid = true;
    return true;
}


void PCB_ROUTE_FIELD::EditFinish( GENERATOR_TOOL* aTool, BOARD* aBoard, BOARD_COMMIT* aCommit )
{
    if( !( GetFlags() & IN_EDIT ) )
        return;

    ClearFlags( IN_EDIT );

    if( m_pendingValid && aCommit )
    {
        for( BOARD_ITEM* old : Built() )
        {
            RemoveItem( old );
            aCommit->Remove( old );
        }

        for( BOARD_ITEM* item : m_pending )
        {
            aCommit->Add( item );
            AddItem( item );
        }
    }
    else
    {
        for( BOARD_ITEM* item : m_pending )
            delete item;
    }

    m_pending.clear();
    m_pendingValid = false;
}


void PCB_ROUTE_FIELD::EditCancel( GENERATOR_TOOL* aTool, BOARD* aBoard, BOARD_COMMIT* aCommit )
{
    ClearFlags( IN_EDIT );

    for( BOARD_ITEM* item : m_pending )
        delete item;

    m_pending.clear();
    m_pendingValid = false;
}


void PCB_ROUTE_FIELD::Remove( GENERATOR_TOOL* aTool, BOARD* aBoard, BOARD_COMMIT* aCommit )
{
    if( !aCommit )
        return;

    for( EDA_ITEM* member : GetItems() )
        aCommit->Remove( member );

    aCommit->Remove( this );
}


void PCB_ROUTE_FIELD::ShowPropertiesDialog( PCB_BASE_EDIT_FRAME* aEditFrame )
{
    if( aEditFrame && aEditFrame->GetToolManager() )
    {
        aEditFrame->GetToolManager()->PostAction( "pcbnew.RouteField.Edit",
                                                  static_cast<PCB_GENERATOR*>( this ) );
    }
}


// ---- Saving ----


std::string PCB_ROUTE_FIELD::ToJson() const
{
    json j;
    j["version"] = 1;
    // An old save's parts are converted when there is a board to convert them on
    if( const BOARD* board = GetBoard(); board && m_def.HasOldParts() )
    {
        FIELD_DEF def = m_def;
        FieldMigrate( def, board );
        j["field"] = json::parse( def.ToJson() );
    }
    else
    {
        j["field"] = json::parse( m_def.ToJson() );
    }

    j["built"] = { { "connections", m_connections },
                   { "needed", m_needed },
                   { "left_out", m_leftOut },
                   { "digest", m_digest },
                   { "signature", m_builtSignature } };
    j["tried"] = m_triedSignature;
    j["attention"] = std::string( m_attention.ToUTF8() );
    return j.dump();
}


bool PCB_ROUTE_FIELD::FromJson( const std::string& aJson )
{
    json j = json::parse( aJson, nullptr, false );

    if( j.is_discarded() || !j.is_object() || !j.contains( "field" ) )
        return false;

    try
    {
        FIELD_DEF def;

        if( !def.FromJson( j["field"].dump() ) )
            return false;

        m_def = def;

        const json built = j.value( "built", json::object() );

        m_connections = built.value( "connections", 0 );
        m_needed = built.value( "needed", 0 );
        m_leftOut = built.value( "left_out", 0 );
        m_digest = built.value( "digest", std::string() );
        m_builtSignature = built.value( "signature", std::string() );
        m_triedSignature = j.value( "tried", std::string() );
        m_attention = wxString::FromUTF8( j.value( "attention", std::string() ) );
    }
    catch( const std::exception& )
    {
        return false;
    }

    if( const FIELD_SHAPE* shape = m_def.Planned() )
        m_origin = shape->m_points.front();

    return true;
}


const STRING_ANY_MAP PCB_ROUTE_FIELD::GetProperties() const
{
    STRING_ANY_MAP props = PCB_GENERATOR::GetProperties();

    props.set( DEFINITION_KEY, wxString::FromUTF8( ToJson() ) );
    return props;
}


void PCB_ROUTE_FIELD::SetProperties( const STRING_ANY_MAP& aProps )
{
    PCB_GENERATOR::SetProperties( aProps );

    wxString definition;

    if( aProps.get_to( DEFINITION_KEY, definition ) )
        FromJson( std::string( definition.ToUTF8() ) );
}


std::vector<std::pair<wxString, wxVariant>> PCB_ROUTE_FIELD::GetRowData()
{
    return { { _HKI( "Connections" ), wxString::Format( wxS( "%d of %d" ), m_connections,
                                                         m_needed ) },
             { _HKI( "Status" ), GetStatusText() } };
}


void PCB_ROUTE_FIELD::GetMsgPanelInfo( EDA_DRAW_FRAME* aFrame,
                                       std::vector<MSG_PANEL_ITEM>& aList )
{
    aList.emplace_back( _( "Route Field" ), GetName() );
    aList.emplace_back( _( "Connections" ), wxString::Format( wxS( "%d of %d" ), m_connections,
                                                              m_needed ) );
    aList.emplace_back( _( "Left out" ), wxString::Format( wxS( "%d" ), m_leftOut ) );
    aList.emplace_back( _( "Status" ), GetStatusText() );
}


void PCB_ROUTE_FIELD::swapData( BOARD_ITEM* aImage )
{
    PCB_ROUTE_FIELD* image = dynamic_cast<PCB_ROUTE_FIELD*>( aImage );

    wxCHECK( image, /* void */ );

    std::vector<BOARD_ITEM*> pending = std::move( m_pending );
    bool                     pendingValid = m_pendingValid;

    std::swap( *this, *image );

    m_pending = std::move( pending );
    m_pendingValid = pendingValid;
    image->m_pending.clear();
    image->m_pendingValid = false;

    swapChildOwnership( image );
}


static struct PCB_ROUTE_FIELD_DESC
{
    PCB_ROUTE_FIELD_DESC()
    {
        PROPERTY_MANAGER& propMgr = PROPERTY_MANAGER::Instance();
        REGISTER_TYPE( PCB_ROUTE_FIELD );
        propMgr.AddTypeCast( new TYPE_CAST<PCB_ROUTE_FIELD, PCB_GENERATOR> );
        propMgr.AddTypeCast( new TYPE_CAST<PCB_ROUTE_FIELD, BOARD_ITEM> );
        propMgr.InheritsAfter( TYPE_HASH( PCB_ROUTE_FIELD ), TYPE_HASH( PCB_GENERATOR ) );
        propMgr.InheritsAfter( TYPE_HASH( PCB_ROUTE_FIELD ), TYPE_HASH( BOARD_ITEM ) );

        const wxString groupTab = _HKI( "Route Field" );

        propMgr.AddProperty( new PROPERTY<PCB_ROUTE_FIELD, wxString>( _HKI( "Field Status" ),
                    NO_SETTER( PCB_ROUTE_FIELD, wxString ), &PCB_ROUTE_FIELD::GetStatusText ),
                    groupTab )
                .SetIsHiddenFromLibraryEditors();

        propMgr.Mask( TYPE_HASH( PCB_ROUTE_FIELD ), TYPE_HASH( BOARD_ITEM ), _HKI( "Layer" ) );
    }
} _PCB_ROUTE_FIELD_DESC;


static GENERATORS_MGR::REGISTER<PCB_ROUTE_FIELD> registerMe;
