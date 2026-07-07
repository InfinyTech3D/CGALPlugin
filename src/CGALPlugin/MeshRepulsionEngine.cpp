/*****************************************************************************
*                - Copyright (C) 2020-Present InfinyTech3D -                *
*                                                                           *
* This file is part of the InfinyToolkit plugin for the SOFA framework.     *
*                                                                           *
* This file is dual-licensed:                                               *
*                                                                           *
* 1) Commercial License:                                                    *
*      This file may be used under the terms of a valid commercial license  *
*      agreement provided wih the software by InfinyTech3D.                 *
*                                                                           *
* 2) GNU General Public License (GPLv3) Usage                               *
*      Alternatively, this file may be used under the terms of the          *
*      GNU General Public License version 3 as published by the             *
*      Free Software Foundation: https://www.gnu.org/licenses/gpl-3.0.html  *
*                                                                           *
* Contact: contact@infinytech3d.com                                         *
* Further information: https://infinytech3d.com                             *
****************************************************************************/
#define SOFA_COMPONENT_NEARESTTEXCOORDS_CPP
#include <CGALPlugin/MeshRepulsionEngine.h>

#include <sofa/core/ObjectFactory.h>
#include <sofa/core/visual/VisualParams.h>
#include <sofa/simulation/AnimateEndEvent.h>

#include <CGAL/Side_of_triangle_mesh.h>
#include <CGAL/boost/graph/graph_traits_Surface_mesh.h>
#include <CGAL/number_utils.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace cgal
{

    using namespace sofa;
    using namespace sofa::defaulttype;
    using namespace sofa::helper;

    void registerMeshRepulsionEngine(sofa::core::ObjectFactory* factory)
    {
        factory->registerObjects(sofa::core::ObjectRegistrationData(
            "MeshRepulsionEngine: SOFA/CGAL local non-rigid repulsion with SOFA rest-position stabilization")
            .add<MeshRepulsionEngine>());
    }

    MeshRepulsionEngine::MeshRepulsionEngine()
        : l_masterState(initLink("masterState", "link to the master MechanicalState"))
        , l_masterTopology(initLink("masterTopology", "link to the master BaseMeshTopology"))
        , l_slaveState(initLink("slaveState", "link to the slave MechanicalState"))
        , l_slaveTopology(initLink("slaveTopology", "link to the slave BaseMeshTopology"))
        , d_enableCgalDetection(initData(&d_enableCgalDetection, true, "enableCgalDetection", "Enable CGAL inside/outside detection"))
        , d_rebuildMasterEveryStep(initData(&d_rebuildMasterEveryStep, false, "rebuildMasterEveryStep", "Rebuild the master CGAL mesh at every animation step"))
        , d_logEveryNSteps(initData(&d_logEveryNSteps, static_cast<unsigned int>(1), "logEveryNSteps", "Print diagnostics every N animation steps"))
        , d_runDetectionAtInit(initData(&d_runDetectionAtInit, true, "runDetectionAtInit", "Run one detection/update during bwdInit()"))
        , d_logAsWarning(initData(&d_logAsWarning, true, "logAsWarning", "Print diagnostics with msg_warning instead of msg_info"))
        , d_writeCsv(initData(&d_writeCsv, true, "writeCsv", "Write diagnostics to a CSV file"))
        , d_csvFilePath(initData(&d_csvFilePath, std::string("MeshRepulsion_PR02B_diagnostics.csv"), "csvFilePath", "CSV file path for diagnostics"))
        , d_enablePositionUpdate(initData(&d_enablePositionUpdate, true, "enablePositionUpdate", "Enable PR02B local non-rigid position update for inside slave vertices"))
        , d_safetyDistance(initData(&d_safetyDistance, 0.25, "safetyDistance", "Distance kept outside the master surface after closest-point projection"))
        , d_maxStep(initData(&d_maxStep, 0.25, "maxStep", "Maximum displacement applied to one vertex per update step"))
        , d_alpha(initData(&d_alpha, 0.5, "alpha", "Smoothness factor applied to the computed correction before clamping"))
        , d_maxMovedVerticesPerStep(initData(&d_maxMovedVerticesPerStep, static_cast<unsigned int>(0), "maxMovedVerticesPerStep", "Maximum number of inside vertices moved per step. 0 means unlimited"))
        , d_updateRestPosition(initData(&d_updateRestPosition, true, "updateRestPosition", "Also update slave restPosition after accepting the CGAL correction so SOFA FEM does not pull vertices back inside the master"))
        , d_rejectIfInsideIncreases(initData(&d_rejectIfInsideIncreases, true, "rejectIfInsideIncreases", "Reject the whole correction step if the number of inside vertices increases"))
        , d_maxCorrectionSteps(initData(&d_maxCorrectionSteps, static_cast<unsigned int>(300), "maxCorrectionSteps", "Stop applying CGAL correction after this number of update steps. 0 means unlimited"))
        , d_lastStep(initData(&d_lastStep, static_cast<unsigned int>(0), "lastStep", "Last diagnostic step"))
        , d_lastMasterVertexCount(initData(&d_lastMasterVertexCount, static_cast<unsigned int>(0), "lastMasterVertexCount", "Last master vertex count"))
        , d_lastMasterTriangleCount(initData(&d_lastMasterTriangleCount, static_cast<unsigned int>(0), "lastMasterTriangleCount", "Last master triangle count"))
        , d_lastSlaveVertexCount(initData(&d_lastSlaveVertexCount, static_cast<unsigned int>(0), "lastSlaveVertexCount", "Last slave vertex count"))
        , d_lastSlaveTriangleCount(initData(&d_lastSlaveTriangleCount, static_cast<unsigned int>(0), "lastSlaveTriangleCount", "Last slave triangle count"))
        , d_lastInsideCount(initData(&d_lastInsideCount, static_cast<unsigned int>(0), "lastInsideCount", "Last slave vertices inside master after the update"))
        , d_lastBoundaryCount(initData(&d_lastBoundaryCount, static_cast<unsigned int>(0), "lastBoundaryCount", "Last slave vertices on master boundary after the update"))
        , d_lastOutsideCount(initData(&d_lastOutsideCount, static_cast<unsigned int>(0), "lastOutsideCount", "Last slave vertices outside master after the update"))
        , d_lastSlaveCgalFaceCount(initData(&d_lastSlaveCgalFaceCount, static_cast<unsigned int>(0), "lastSlaveCgalFaceCount", "Last CGAL slave face count"))
        , d_lastInsideBeforeCount(initData(&d_lastInsideBeforeCount, static_cast<unsigned int>(0), "lastInsideBeforeCount", "Inside count before PR02A update"))
        , d_lastInsideAfterCount(initData(&d_lastInsideAfterCount, static_cast<unsigned int>(0), "lastInsideAfterCount", "Inside count after PR02A update"))
        , d_lastMovedCount(initData(&d_lastMovedCount, static_cast<unsigned int>(0), "lastMovedCount", "Number of vertices moved by the last PR02A update"))
        , d_lastMaxAppliedDisplacement(initData(&d_lastMaxAppliedDisplacement, 0.0, "lastMaxAppliedDisplacement", "Maximum displacement applied during the last PR02A update"))
        , d_lastMeanAppliedDisplacement(initData(&d_lastMeanAppliedDisplacement, 0.0, "lastMeanAppliedDisplacement", "Mean displacement applied during the last PR02A update"))
    {
        f_listening.setValue(true);
        std::cout << "LOADED MeshRepulsionEngine PR02B rest-position-stabilized-local-repulsion" << std::endl;
    }

    MeshRepulsionEngine::~MeshRepulsionEngine() = default;

    void MeshRepulsionEngine::init()
    {
        if (!l_masterState.get() || !l_slaveState.get() || !l_masterTopology.get() || !l_slaveTopology.get())
        {
            msg_error() << "MeshRepulsionEngine invalid links. Expected masterState, slaveState, masterTopology and slaveTopology.";
            sofa::core::objectmodel::BaseObject::d_componentState.setValue(sofa::core::objectmodel::ComponentState::Invalid);
            return;
        }

        sofa::core::objectmodel::BaseObject::d_componentState.setValue(sofa::core::objectmodel::ComponentState::Valid);

        std::cout << " init(): links are valid. Detection/update will run in bwdInit() and on AnimateEndEvent. "
            << "runDetectionAtInit=" << (d_runDetectionAtInit.getValue() ? "true" : "false")
            << " enablePositionUpdate=" << (d_enablePositionUpdate.getValue() ? "true" : "false")
            << std::endl;
    }

    void MeshRepulsionEngine::bwdInit()
    {
        if (d_componentState.getValue() != sofa::core::objectmodel::ComponentState::Valid)
        {
            return;
        }

        std::cout << " bwdInit(): post-init diagnostic/update point reached." << std::endl;

        if (d_runDetectionAtInit.getValue())
        {
            updateIntersectedPositions();
        }
    }

    void MeshRepulsionEngine::doUpdate()
    {
        // Work is performed in bwdInit() and handleEvent().
    }

    MeshRepulsionEngine::CgalPoint MeshRepulsionEngine::toCgalPoint(const Coord& p)
    {
        return CgalPoint(static_cast<double>(p[0]), static_cast<double>(p[1]), static_cast<double>(p[2]));
    }

    double MeshRepulsionEngine::squaredNorm(const CgalVector& v)
    {
        return CGAL::to_double(v.squared_length());
    }

    double MeshRepulsionEngine::norm(const CgalVector& v)
    {
        return std::sqrt(std::max(0.0, squaredNorm(v)));
    }

    bool MeshRepulsionEngine::buildSurfaceMeshFromSofa(
        const VecCoord& positions,
        sofa::core::topology::BaseMeshTopology* topology,
        CgalSurfaceMesh& outputMesh,
        std::string& errorMessage) const
    {
        outputMesh.clear();
        errorMessage.clear();

        if (!topology)
        {
            errorMessage = "null topology";
            return false;
        }

        if (positions.empty())
        {
            errorMessage = "empty position vector";
            return false;
        }

        const auto nbTriangles = topology->getNbTriangles();
        if (nbTriangles == 0)
        {
            errorMessage = "topology has no triangles; PR02A needs a surface topology for inside/outside tests";
            return false;
        }

        std::vector<CgalSurfaceMesh::Vertex_index> vertexMap;
        vertexMap.reserve(positions.size());
        for (const Coord& p : positions)
        {
            vertexMap.emplace_back(outputMesh.add_vertex(toCgalPoint(p)));
        }

        std::size_t invalidTriangles = 0;
        std::size_t rejectedTriangles = 0;

        for (std::size_t i = 0; i < static_cast<std::size_t>(nbTriangles); ++i)
        {
            const auto tri = topology->getTriangle(i);
            const auto a = static_cast<std::size_t>(tri[0]);
            const auto b = static_cast<std::size_t>(tri[1]);
            const auto c = static_cast<std::size_t>(tri[2]);

            if (a >= positions.size() || b >= positions.size() || c >= positions.size() || a == b || b == c || a == c)
            {
                ++invalidTriangles;
                continue;
            }

            auto f = outputMesh.add_face(vertexMap[a], vertexMap[b], vertexMap[c]);
            if (f == CgalSurfaceMesh::null_face())
            {
                f = outputMesh.add_face(vertexMap[a], vertexMap[c], vertexMap[b]);
            }

            if (f == CgalSurfaceMesh::null_face())
            {
                ++rejectedTriangles;
            }
        }

        if (outputMesh.number_of_faces() == 0)
        {
            std::ostringstream oss;
            oss << "no valid CGAL face created from " << nbTriangles
                << " SOFA triangles; invalid=" << invalidTriangles
                << ", rejected=" << rejectedTriangles;
            errorMessage = oss.str();
            return false;
        }

        if (invalidTriangles > 0 || rejectedTriangles > 0)
        {
            std::ostringstream oss;
            oss << "surface mesh built with warnings: invalid=" << invalidTriangles
                << ", rejected=" << rejectedTriangles;
            errorMessage = oss.str();
        }

        return true;
    }

    bool MeshRepulsionEngine::rebuildMasterCgalStructures(const VecCoord& masterVertices)
    {
        m_masterCgalMesh = std::make_unique<CgalSurfaceMesh>();
        m_masterAabbTree.reset();
        m_hasMasterCentroid = false;

        std::string errorMessage;
        if (!buildSurfaceMeshFromSofa(masterVertices, l_masterTopology.get(), *m_masterCgalMesh, errorMessage))
        {
            msg_error() << "Could not build master CGAL mesh: " << errorMessage;
            m_masterCgalMesh.reset();
            return false;
        }

        if (!errorMessage.empty())
        {
            msg_warning() << "Master CGAL mesh warning: " << errorMessage;
        }

        double sx = 0.0;
        double sy = 0.0;
        double sz = 0.0;
        for (const Coord& p : masterVertices)
        {
            sx += static_cast<double>(p[0]);
            sy += static_cast<double>(p[1]);
            sz += static_cast<double>(p[2]);
        }

        if (!masterVertices.empty())
        {
            const double inv = 1.0 / static_cast<double>(masterVertices.size());
            m_masterCentroid = CgalPoint(sx * inv, sy * inv, sz * inv);
            m_hasMasterCentroid = true;
        }

        m_masterAabbTree = std::make_unique<CgalAabbTree>(
            faces(*m_masterCgalMesh).first,
            faces(*m_masterCgalMesh).second,
            *m_masterCgalMesh);
        m_masterAabbTree->accelerate_distance_queries();

        msg_info() << "Master CGAL structures built: vertices=" << m_masterCgalMesh->number_of_vertices()
            << " faces=" << m_masterCgalMesh->number_of_faces();
        return true;
    }

    bool MeshRepulsionEngine::computeRepulsionMove(const Coord& currentPosition, Coord& movedPosition, double& appliedDisplacement) const
    {
        appliedDisplacement = 0.0;
        movedPosition = currentPosition;

        if (!m_masterAabbTree)
        {
            return false;
        }

        const double alpha = std::max(0.0, d_alpha.getValue());
        const double maxStep = std::max(0.0, d_maxStep.getValue());
        const double safetyDistance = std::max(0.0, d_safetyDistance.getValue());

        if (alpha <= 0.0 || maxStep <= 0.0)
        {
            return false;
        }

        const CgalPoint p = toCgalPoint(currentPosition);
        const CgalPoint closest = m_masterAabbTree->closest_point(p);

        // Direction from the inside point toward the closest master surface point.
        CgalVector outwardDirection = closest - p;
        double directionNorm = norm(outwardDirection);

        // Degenerate fallback. This can happen when the point is already exactly on the surface.
        if (directionNorm < 1.0e-12 && m_hasMasterCentroid)
        {
            outwardDirection = p - m_masterCentroid;
            directionNorm = norm(outwardDirection);
        }

        if (directionNorm < 1.0e-12)
        {
            outwardDirection = CgalVector(1.0, 0.0, 0.0);
            directionNorm = 1.0;
        }

        const CgalVector unitDirection = outwardDirection / directionNorm;
        const CgalPoint target = closest + unitDirection * safetyDistance;
        const CgalVector fullDelta = target - p;
        const double fullDeltaNorm = norm(fullDelta);

        if (fullDeltaNorm < 1.0e-12)
        {
            return false;
        }

        double scale = alpha;
        const double scaledLength = fullDeltaNorm * scale;
        if (scaledLength > maxStep)
        {
            scale = maxStep / fullDeltaNorm;
        }

        const CgalVector appliedDelta = fullDelta * scale;
        appliedDisplacement = norm(appliedDelta);

        if (appliedDisplacement < 1.0e-12)
        {
            return false;
        }

        movedPosition[0] = currentPosition[0] + static_cast<double>(appliedDelta.x());
        movedPosition[1] = currentPosition[1] + static_cast<double>(appliedDelta.y());
        movedPosition[2] = currentPosition[2] + static_cast<double>(appliedDelta.z());
        return true;
    }

    void MeshRepulsionEngine::updateIntersectedPositions()
    {
        ++m_stepCounter;
        std::cout << "[PR02B] updateIntersectedPositions() called, step=" << m_stepCounter << std::endl;

        if (!d_enableCgalDetection.getValue())
        {
            return;
        }

        if (!l_masterState.get() || !l_slaveState.get() || !l_masterTopology.get() || !l_slaveTopology.get())
        {
            msg_error() << "MeshRepulsionEngine links became invalid during simulation.";
            return;
        }

        sofa::helper::ReadAccessor<VecCoord> masterVertices =
            l_masterState.get()->read(sofa::core::vec_id::read_access::position)->getValue();

        auto* masterTopology = l_masterTopology.get();
        auto* slaveTopology = l_slaveTopology.get();

        if (!m_masterCgalMesh || !m_masterAabbTree || d_rebuildMasterEveryStep.getValue())
        {
            if (!rebuildMasterCgalStructures(masterVertices))
            {
                return;
            }
        }

        CGAL::Side_of_triangle_mesh<CgalSurfaceMesh, Kernel> insideTester(*m_masterCgalMesh);

        sofa::helper::ReadAccessor<VecCoord> slaveVerticesRead =
            l_slaveState.get()->read(sofa::core::vec_id::read_access::position)->getValue();

        VecCoord currentPositions;
        currentPositions.resize(slaveVerticesRead.size());
        for (std::size_t i = 0; i < slaveVerticesRead.size(); ++i)
        {
            currentPositions[i] = slaveVerticesRead[i];
        }

        std::size_t insideBeforeCount = 0;
        std::size_t boundaryBeforeCount = 0;
        std::size_t outsideBeforeCount = 0;
        std::vector<std::size_t> insideIndices;
        insideIndices.reserve(currentPositions.size());

        for (std::size_t i = 0; i < currentPositions.size(); ++i)
        {
            const auto side = insideTester(toCgalPoint(currentPositions[i]));
            if (side == CGAL::ON_BOUNDED_SIDE)
            {
                ++insideBeforeCount;
                insideIndices.emplace_back(i);
            }
            else if (side == CGAL::ON_BOUNDARY)
            {
                ++boundaryBeforeCount;
            }
            else
            {
                ++outsideBeforeCount;
            }
        }

        VecCoord proposedPositions;
        proposedPositions.resize(currentPositions.size());
        for (std::size_t i = 0; i < currentPositions.size(); ++i)
        {
            proposedPositions[i] = currentPositions[i];
        }

        std::size_t movedCount = 0;
        double maxAppliedDisplacement = 0.0;
        double sumAppliedDisplacement = 0.0;

        const unsigned int maxCorrectionSteps = d_maxCorrectionSteps.getValue();
        const bool correctionAllowedByStepLimit = (maxCorrectionSteps == 0)
            || (m_stepCounter <= static_cast<std::size_t>(maxCorrectionSteps));

        if (d_enablePositionUpdate.getValue() && correctionAllowedByStepLimit && !insideIndices.empty())
        {
            const unsigned int maxMoved = d_maxMovedVerticesPerStep.getValue();
            const std::size_t movementLimit = (maxMoved == 0)
                ? insideIndices.size()
                : std::min<std::size_t>(insideIndices.size(), static_cast<std::size_t>(maxMoved));

            for (std::size_t k = 0; k < movementLimit; ++k)
            {
                const std::size_t vertexId = insideIndices[k];
                Coord movedPosition;
                double displacement = 0.0;
                if (computeRepulsionMove(currentPositions[vertexId], movedPosition, displacement))
                {
                    proposedPositions[vertexId] = movedPosition;
                    ++movedCount;
                    sumAppliedDisplacement += displacement;
                    maxAppliedDisplacement = std::max(maxAppliedDisplacement, displacement);
                }
            }
        }

        std::size_t insideAfterCount = 0;
        std::size_t boundaryAfterCount = 0;
        std::size_t outsideAfterCount = 0;
        for (std::size_t i = 0; i < proposedPositions.size(); ++i)
        {
            const auto side = insideTester(toCgalPoint(proposedPositions[i]));
            if (side == CGAL::ON_BOUNDED_SIDE)
            {
                ++insideAfterCount;
            }
            else if (side == CGAL::ON_BOUNDARY)
            {
                ++boundaryAfterCount;
            }
            else
            {
                ++outsideAfterCount;
            }
        }

        bool acceptCorrection = (movedCount > 0);
        if (d_rejectIfInsideIncreases.getValue() && insideAfterCount > insideBeforeCount)
        {
            acceptCorrection = false;
            insideAfterCount = insideBeforeCount;
            boundaryAfterCount = boundaryBeforeCount;
            outsideAfterCount = outsideBeforeCount;
            movedCount = 0;
            sumAppliedDisplacement = 0.0;
            maxAppliedDisplacement = 0.0;
            proposedPositions = currentPositions;
            msg_warning() << "[PR02B] Rejected correction step because inside vertices increased.";
        }

        if (acceptCorrection)
        {
            sofa::helper::WriteAccessor<sofa::core::objectmodel::Data<VecCoord> > slaveVerticesWrite =
                *l_slaveState.get()->write(sofa::core::vec_id::write_access::position);

            for (std::size_t i = 0; i < proposedPositions.size(); ++i)
            {
                slaveVerticesWrite[i] = proposedPositions[i];
            }

            if (d_updateRestPosition.getValue())
            {
                sofa::helper::WriteAccessor<sofa::core::objectmodel::Data<VecCoord> > slaveRestVerticesWrite =
                    *l_slaveState.get()->write(sofa::core::vec_id::write_access::restPosition);

                for (std::size_t i = 0; i < proposedPositions.size(); ++i)
                {
                    slaveRestVerticesWrite[i] = proposedPositions[i];
                }
            }
        }

        CgalSurfaceMesh slaveCgalMesh;
        std::string slaveBuildWarning;
        const bool slaveMeshOk = buildSurfaceMeshFromSofa(proposedPositions, slaveTopology, slaveCgalMesh, slaveBuildWarning);
        if (!slaveMeshOk)
        {
            msg_warning() << "Could not build slave CGAL surface mesh: " << slaveBuildWarning;
        }

        const auto masterTriangleCount = static_cast<unsigned int>(masterTopology->getNbTriangles());
        const auto slaveTriangleCount = static_cast<unsigned int>(slaveTopology->getNbTriangles());
        const auto slaveCgalFaceCount = static_cast<unsigned int>(slaveMeshOk ? slaveCgalMesh.number_of_faces() : 0);
        const double meanAppliedDisplacement = (movedCount > 0)
            ? sumAppliedDisplacement / static_cast<double>(movedCount)
            : 0.0;

        d_lastStep.setValue(static_cast<unsigned int>(m_stepCounter));
        d_lastMasterVertexCount.setValue(static_cast<unsigned int>(masterVertices.size()));
        d_lastMasterTriangleCount.setValue(masterTriangleCount);
        d_lastSlaveVertexCount.setValue(static_cast<unsigned int>(currentPositions.size()));
        d_lastSlaveTriangleCount.setValue(slaveTriangleCount);
        d_lastInsideCount.setValue(static_cast<unsigned int>(insideAfterCount));
        d_lastBoundaryCount.setValue(static_cast<unsigned int>(boundaryAfterCount));
        d_lastOutsideCount.setValue(static_cast<unsigned int>(outsideAfterCount));
        d_lastSlaveCgalFaceCount.setValue(slaveCgalFaceCount);
        d_lastInsideBeforeCount.setValue(static_cast<unsigned int>(insideBeforeCount));
        d_lastInsideAfterCount.setValue(static_cast<unsigned int>(insideAfterCount));
        d_lastMovedCount.setValue(static_cast<unsigned int>(movedCount));
        d_lastMaxAppliedDisplacement.setValue(maxAppliedDisplacement);
        d_lastMeanAppliedDisplacement.setValue(meanAppliedDisplacement);

        const unsigned int logEvery = std::max(1u, d_logEveryNSteps.getValue());
        if ((m_stepCounter % logEvery) == 0)
        {
            std::ostringstream oss;
            oss << "[PR02B CGAL local repulsion + rest update] step=" << m_stepCounter
                << " masterVertices=" << masterVertices.size()
                << " masterTriangles=" << masterTriangleCount
                << " slaveVertices=" << currentPositions.size()
                << " slaveTriangles=" << slaveTriangleCount
                << " insideBefore=" << insideBeforeCount
                << " boundaryBefore=" << boundaryBeforeCount
                << " outsideBefore=" << outsideBeforeCount
                << " moved=" << movedCount
                << " accepted=" << (acceptCorrection ? 1 : 0)
                << " updateRestPosition=" << (d_updateRestPosition.getValue() ? 1 : 0)
                << " maxAppliedDisplacement=" << maxAppliedDisplacement
                << " meanAppliedDisplacement=" << meanAppliedDisplacement
                << " insideAfter=" << insideAfterCount
                << " boundaryAfter=" << boundaryAfterCount
                << " outsideAfter=" << outsideAfterCount
                << " slaveCgalFaces=" << slaveCgalFaceCount;

            std::cout << oss.str() << std::endl;
            if (d_logAsWarning.getValue())
            {
                msg_warning() << oss.str();
            }
            else
            {
                msg_info() << oss.str();
            }

            if (!slaveBuildWarning.empty())
            {
                msg_warning() << "Slave CGAL mesh warning: " << slaveBuildWarning;
            }
        }

        if (d_writeCsv.getValue())
        {
            const std::string path = d_csvFilePath.getValue();
            const bool writeHeader = (m_stepCounter == 1);
            std::ofstream csv(path, std::ios::app);
            if (csv)
            {
                if (writeHeader)
                {
                    csv << "step,masterVertices,masterTriangles,slaveVertices,slaveTriangles,insideBefore,boundaryBefore,outsideBefore,moved,accepted,updateRestPosition,maxAppliedDisplacement,meanAppliedDisplacement,insideAfter,boundaryAfter,outsideAfter,slaveCgalFaces\n";
                }
                csv << m_stepCounter << ','
                    << masterVertices.size() << ','
                    << masterTriangleCount << ','
                    << currentPositions.size() << ','
                    << slaveTriangleCount << ','
                    << insideBeforeCount << ','
                    << boundaryBeforeCount << ','
                    << outsideBeforeCount << ','
                    << movedCount << ','
                    << (acceptCorrection ? 1 : 0) << ','
                    << (d_updateRestPosition.getValue() ? 1 : 0) << ','
                    << maxAppliedDisplacement << ','
                    << meanAppliedDisplacement << ','
                    << insideAfterCount << ','
                    << boundaryAfterCount << ','
                    << outsideAfterCount << ','
                    << slaveCgalFaceCount << "\n";
            }
            else
            {
                msg_warning() << "Could not open diagnostic CSV: " << path;
            }
        }
    }

    void MeshRepulsionEngine::handleEvent(sofa::core::objectmodel::Event* event)
    {
        if (d_componentState.getValue() != sofa::core::objectmodel::ComponentState::Valid)
        {
            return;
        }

        if (sofa::simulation::AnimateEndEvent::checkEventType(event))
        {
            updateIntersectedPositions();
        }
    }

    void MeshRepulsionEngine::draw(const core::visual::VisualParams*)
    {
        // No custom debug for now.
    }

}
