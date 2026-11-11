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

#include "field_worker.h"

#include <chrono>


FIELD_WORKER::FIELD_WORKER()
{
    m_thread = std::thread( [this]() { run(); } );
}


FIELD_WORKER::~FIELD_WORKER()
{
    {
        std::lock_guard<std::mutex> lock( m_mutex );
        m_quit = true;
        m_pending.reset();
        m_done = nullptr;
    }

    m_wake.notify_all();

    // A plan in progress finishes first (the core cannot be stopped midway; 2 s at most today)
    if( m_thread.joinable() )
        m_thread.join();
}


void FIELD_WORKER::SetDone( DONE aDone )
{
    std::lock_guard<std::mutex> lock( m_mutex );
    m_done = std::move( aDone );
}


uint64_t FIELD_WORKER::Submit( std::shared_ptr<const FIELD_SCENE> aScene,
                               const FIELD_SHAPES& aShapes, bool aWarm )
{
    uint64_t id;

    {
        std::lock_guard<std::mutex> lock( m_mutex );
        id = m_nextId++;
        m_pending = std::make_unique<REQUEST>();
        m_pending->m_id = id;
        m_pending->m_scene = std::move( aScene );
        m_pending->m_shapes = aShapes;
        m_pending->m_warm = aWarm;
    }

    m_wake.notify_all();
    return id;
}


std::shared_ptr<FIELD_RESULT> FIELD_WORKER::Wait( uint64_t aId )
{
    std::unique_lock<std::mutex> lock( m_mutex );

    m_doneCv.wait( lock,
                   [&]()
                   {
                       return m_quit || ( m_latest && m_latest->m_id >= aId )
                              || ( !m_pending && !m_working );
                   } );

    return m_latest && m_latest->m_id >= aId ? m_latest : nullptr;
}


std::shared_ptr<FIELD_RESULT> FIELD_WORKER::Latest() const
{
    std::lock_guard<std::mutex> lock( m_mutex );
    return m_latest;
}


bool FIELD_WORKER::Busy() const
{
    std::lock_guard<std::mutex> lock( m_mutex );
    return m_working || m_pending;
}


std::shared_ptr<FIELD_RESULT> FIELD_WORKER::PlanNow( std::shared_ptr<const FIELD_SCENE> aScene,
                                                     const FIELD_SHAPES& aShapes,
                                                     std::unique_ptr<fp::Planner>& aPlanner,
                                                     std::string& aPlannerKey, bool aWarm )
{
    auto result = std::make_shared<FIELD_RESULT>();
    auto t0 = std::chrono::steady_clock::now();

    result->m_scene = aScene;
    result->m_shapes = aShapes;
    result->m_warm = aWarm;

    // A planner is kept for one board and one kind of shapes
    const std::string key = aScene->m_key + ( aShapes.m_field ? ":field" : ":chart" );

    try
    {
        if( aPlanner && aPlannerKey == key )
        {
            if( aShapes.m_field )
                aPlanner->set_field( aShapes.m_spec );
            else
                aPlanner->set_chart( aShapes.m_chart );

            result->m_reused = true;
        }
        else
        {
            fp::Scene scene = aScene->m_scene;

            scene.field = aShapes.m_field ? aShapes.m_spec : fp::FieldSpec();
            scene.chart = aShapes.m_chart;
            aPlanner = std::make_unique<fp::Planner>( scene );
            aPlannerKey = key;
        }

        // Warm while dragging (the last plan's lanes and dots first, one round); cold forgets
        aPlanner->set_warm( aWarm );
        result->m_plan = aPlanner->plan();
    }
    catch( const std::exception& e )
    {
        result->m_error = e.what();
        aPlanner.reset();
        aPlannerKey.clear();
    }

    result->m_seconds = std::chrono::duration<double>( std::chrono::steady_clock::now() - t0 )
                                .count();
    return result;
}


void FIELD_WORKER::run()
{
    while( true )
    {
        std::unique_ptr<REQUEST> req;

        {
            std::unique_lock<std::mutex> lock( m_mutex );
            m_wake.wait( lock, [&]() { return m_quit || m_pending; } );

            if( m_quit )
                return;

            req = std::move( m_pending );
            m_working = true;
        }

        std::shared_ptr<FIELD_RESULT> result = PlanNow( req->m_scene, req->m_shapes, m_planner,
                                                        m_plannerKey, req->m_warm );
        result->m_id = req->m_id;

        DONE done;

        {
            std::lock_guard<std::mutex> lock( m_mutex );
            m_latest = result;
            m_working = false;

            // Delivered even when a newer request waits: during a drag the meters follow as
            // fast as plans finish (the tool knows a result is stale by its id)
            done = m_done;
        }

        m_doneCv.notify_all();

        if( done )
            done( result );
    }
}
