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

#include "field_settings.h"

#include <nlohmann/json.hpp>

#include <settings/parameters.h>


static const int fieldSchemaVersion = 0;


FIELD_PROJECT_SETTINGS::FIELD_PROJECT_SETTINGS( JSON_SETTINGS* aParent, const std::string& aPath ) :
        NESTED_SETTINGS( "route_field", fieldSchemaVersion, aParent, aPath, false )
{
    m_params.emplace_back( new PARAM_LAMBDA<nlohmann::json>(
            "settings",
            [this]() -> nlohmann::json
            {
                if( !m_kept )
                    return nlohmann::json();

                // The settings as a field description keeps them
                FIELD_DEF def;
                def.m_settings = m_settings;
                def.m_blend = m_blend;

                nlohmann::json j = nlohmann::json::parse( def.ToJson(), nullptr, false );
                j.erase( "shapes" );
                return j;
            },
            [this]( const nlohmann::json& aJson )
            {
                FIELD_DEF def;

                if( aJson.is_object() && def.FromJson( aJson.dump() ) )
                {
                    m_settings = def.m_settings;
                    m_blend = def.m_blend;
                    m_kept = true;
                }
            },
            nlohmann::json() ) );

    // The params exist only now: load them from the parent
    if( aParent )
        LoadFromFile();
}


void FIELD_PROJECT_SETTINGS::ApplyTo( FIELD_DEF& aDef ) const
{
    if( !m_kept )
        return;

    aDef.m_settings = m_settings;
    aDef.m_blend = m_blend;
}


bool FIELD_PROJECT_SETTINGS::TakeFrom( const FIELD_DEF& aDef )
{
    if( m_kept && m_settings == aDef.m_settings && m_blend == aDef.m_blend )
        return false;

    m_settings = aDef.m_settings;
    m_blend = aDef.m_blend;
    m_kept = true;
    return true;
}
