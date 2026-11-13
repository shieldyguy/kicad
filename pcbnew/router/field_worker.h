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

#ifndef FIELD_WORKER_H
#define FIELD_WORKER_H

#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "field_scene.h"


/// A plan and what it was planned from.
struct FIELD_RESULT
{
    uint64_t                           m_id = 0;      ///< The request's.
    std::shared_ptr<const FIELD_SCENE> m_scene;   ///< The scene planned on; when the plan
                                                  ///< moved parts, the moved board's
                                                  ///< (FieldMovedScene).
    FIELD_SHAPES                       m_shapes;      ///< What was planned on.
    fp::Plan                           m_plan;
    std::string                        m_error;       ///< The planner threw: why.
    double                             m_seconds = 0.0;
    bool                               m_reused = false;   ///< The board's preparation reused.
    bool                               m_warm = false;     ///< Planned warm (while dragging):
                                                           ///< may route a little less than a
                                                           ///< cold plan; never committed.

    bool Ok() const { return m_error.empty(); }
};


/**
 * Plans off the UI thread.  One worker thread; a request replaces any request still waiting
 * (the latest wins: a drag sends one per move and only the newest matters).  The worker keeps
 * its fp::Planner while the board does not change (equal scene keys), so a moved shape only
 * plans again (0.3 to 2 s), without preparing the board again.
 *
 * The done callback runs on the worker thread: the tool hands it to the UI thread.
 */
class FIELD_WORKER
{
public:
    using DONE = std::function<void( std::shared_ptr<FIELD_RESULT> )>;
    using PROGRESS = std::function<void( const std::string& aStage, int aLanded, int aOf )>;

    FIELD_WORKER();
    ~FIELD_WORKER();

    void SetDone( DONE aDone );

    /**
     * Plan aShapes on aScene; returns the request's id.  aWarm: a step of a drag (each net's
     * last lane and dots tried first, one round: fast and steady); a cold plan (all rounds)
     * follows on release.
     */
    uint64_t Submit( std::shared_ptr<const FIELD_SCENE> aScene, const FIELD_SHAPES& aShapes,
                     bool aWarm = false );

    /// Block until request aId (or a later one) is done; its result, or null if none came.
    std::shared_ptr<FIELD_RESULT> Wait( uint64_t aId );

    /// The latest result, or null.
    std::shared_ptr<FIELD_RESULT> Latest() const;

    /// A request is waiting or being planned.
    bool Busy() const;

    /**
     * Plan on the calling thread.  aPlanner is kept and reused when the board is the same (its
     * key) and the shapes are of the same kind (a chart, a field): only the shapes are set
     * again (set_chart, set_field), the board's preparation is kept.  aWarm: the planner warm
     * (fp::Planner::set_warm) for this plan; a cold plan forgets the warm start.  aTrace: the
     * plan is left in the live trace (false: never, as for kicad-cli).
     */
    static std::shared_ptr<FIELD_RESULT> PlanNow( std::shared_ptr<const FIELD_SCENE> aScene,
                                                  const FIELD_SHAPES& aShapes,
                                                  std::unique_ptr<fp::Planner>& aPlanner,
                                                  std::string& aPlannerKey, bool aWarm = false,
                                                  bool aTrace = true,
                                                  const PROGRESS& aProgress = PROGRESS() );

    /**
     * Each cold plan's progress (fp::Planner::set_progress): the stage, the connections landed
     * so far and of how many.  Runs on the worker thread: the tool hands it to the UI thread.
     */
    void SetProgress( PROGRESS aProgress );

private:
    void run();

    mutable std::mutex                 m_mutex;
    std::condition_variable            m_wake;
    std::condition_variable            m_doneCv;
    std::thread                        m_thread;
    bool                               m_quit = false;
    bool                               m_working = false;
    uint64_t                           m_nextId = 1;

    struct REQUEST
    {
        uint64_t                           m_id = 0;
        std::shared_ptr<const FIELD_SCENE> m_scene;   ///< The scene planned on; when the plan
                                                  ///< moved parts, the moved board's
                                                  ///< (FieldMovedScene).
        FIELD_SHAPES                       m_shapes;
        bool                               m_warm = false;
    };

    std::unique_ptr<REQUEST>           m_pending;
    std::shared_ptr<FIELD_RESULT>      m_latest;
    DONE                               m_done;
    PROGRESS                           m_progress;

    // Worker-thread only
    std::unique_ptr<fp::Planner>       m_planner;
    std::string                        m_plannerKey;
};

#endif // FIELD_WORKER_H
