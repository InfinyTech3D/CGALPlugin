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
#include <sofa/core/objectmodel/KeypressedEvent.h>

#include <CGAL/Side_of_triangle_mesh.h>

#include <algorithm>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace cgal
{

    using namespace sofa;
    using namespace sofa::defaulttype;
    using namespace sofa::helper;

    void registerMeshRepulsionEngine(sofa::core::ObjectFactory* factory)
    {
        factory->registerObjects(sofa::core::ObjectRegistrationData(
            "MeshRepulsionEngine: SOFA/CGAL bridge for progressive slave/master repulsion")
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
        , d_runDetectionAtInit(initData(&d_runDetectionAtInit, true, "runDetectionAtInit", "Run one CGAL detection during init()"))
        , d_logAsWarning(initData(&d_logAsWarning, true, "logAsWarning", "Print diagnostics with msg_warning instead of msg_info"))
        , d_writeCsv(initData(&d_writeCsv, true, "writeCsv", "Write diagnostics to a CSV file"))
        , d_csvFilePath(initData(&d_csvFilePath, std::string("MeshRepulsion_diagnostics.csv"), "csvFilePath", "CSV file path for diagnostics"))
        , d_lastStep(initData(&d_lastStep, static_cast<unsigned int>(0), "lastStep", "Last diagnostic step"))
        , d_lastMasterVertexCount(initData(&d_lastMasterVertexCount, static_cast<unsigned int>(0), "lastMasterVertexCount", "Last master vertex count"))
        , d_lastMasterTriangleCount(initData(&d_lastMasterTriangleCount, static_cast<unsigned int>(0), "lastMasterTriangleCount", "Last master triangle count"))
        , d_lastSlaveVertexCount(initData(&d_lastSlaveVertexCount, static_cast<unsigned int>(0), "lastSlaveVertexCount", "Last slave vertex count"))
        , d_lastSlaveTriangleCount(initData(&d_lastSlaveTriangleCount, static_cast<unsigned int>(0), "lastSlaveTriangleCount", "Last slave triangle count"))
        , d_lastInsideCount(initData(&d_lastInsideCount, static_cast<unsigned int>(0), "lastInsideCount", "Last slave vertices inside master"))
        , d_lastBoundaryCount(initData(&d_lastBoundaryCount, static_cast<unsigned int>(0), "lastBoundaryCount", "Last slave vertices on master boundary"))
        , d_lastOutsideCount(initData(&d_lastOutsideCount, static_cast<unsigned int>(0), "lastOutsideCount", "Last slave vertices outside master"))
        , d_lastSlaveCgalFaceCount(initData(&d_lastSlaveCgalFaceCount, static_cast<unsigned int>(0), "lastSlaveCgalFaceCount", "Last CGAL slave face count"))

        //: d_inputPositions(initData(&d_inputPositions, "inputPositions", "Indices of the points on the first model"))
        //, d_mapPositions(initData(&d_mapPositions, "mapPositions", "Indices of the points on the second model"))
        //, d_mapTexCoords(initData(&d_mapTexCoords, "mapTexCoords", "Indices of the points on the second model"))
        //, d_radius(initData(&d_radius, (SReal)1, "radius", "Radius to search corresponding fixed point"))
        //, d_useInterpolation(initData(&d_useInterpolation, false, "useInterpolation", "Radius to search corresponding fixed point"))    
        //, d_drawInterpolation(initData(&d_drawInterpolation, false, "drawInterpolation", "Radius to search corresponding fixed point"))
        //, d_outputTexCoords(initData(&d_outputTexCoords, "outputTexCoords", "Radius to search corresponding fixed point"))
    {
        f_listening.setValue(true);
        std::cout << "LOADED MeshRepulsionEngine loader-position-fix" << std::endl;
    }

    MeshRepulsionEngine::~MeshRepulsionEngine() = default;

    void MeshRepulsionEngine::init()
    {
        // need to add check here if link to the mechanicalObject are correct
        // if not put : sofa::core::objectmodel::BaseObject::d_componentState.setValue(sofa::core::objectmodel::ComponentState::Invalid);
        if (!l_masterState.get() || !l_slaveState.get() || !l_masterTopology.get() || !l_slaveTopology.get())
        {
            msg_error() << "MeshRepulsionEngine invalid links. Expected masterState, slaveState, masterTopology and slaveTopology.";
            sofa::core::objectmodel::BaseObject::d_componentState.setValue(sofa::core::objectmodel::ComponentState::Invalid);
            return;
        }

        sofa::core::objectmodel::BaseObject::d_componentState.setValue(sofa::core::objectmodel::ComponentState::Valid);

        std::cout << "[CGAL detection] init(): links are valid. Detection will run in bwdInit(), after loaders/mechanical objects are initialized. runDetectionAtInit="
            << (d_runDetectionAtInit.getValue() ? "true" : "false") << std::endl;
    }

    void MeshRepulsionEngine::bwdInit()
    {
        if (d_componentState.getValue() != sofa::core::objectmodel::ComponentState::Valid)
        {
            return;
        }

        std::cout << "[CGAL detection] bwdInit(): post-init diagnostic point reached." << std::endl;

        if (d_runDetectionAtInit.getValue())
        {
            updateIntersectedPositions();
        }
    }

    void MeshRepulsionEngine::doUpdate()
    {
        // The engine is event-driven for now. The real work is performed in handleEvent().
        std::cout << "call MeshRepulsionEngine::doUpdate()" << std::endl;

    }

    // HELPER METHOD TO GET A CGAL POINT FROM A SOFA COORD
    MeshRepulsionEngine::CgalPoint MeshRepulsionEngine::toCgalPoint(const Coord& p)
    {
        return CgalPoint(static_cast<double>(p[0]), static_cast<double>(p[1]), static_cast<double>(p[2]));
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
            errorMessage = "topology has no triangles; needs a surface topology for inside/outside tests";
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

    bool MeshRepulsionEngine::rebuildMasterCgalMesh(const VecCoord& masterVertices)
    {
        m_masterCgalMesh = std::make_unique<CgalSurfaceMesh>();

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

        msg_info() << "Master CGAL mesh built: vertices=" << m_masterCgalMesh->number_of_vertices()
            << " faces=" << m_masterCgalMesh->number_of_faces();
        return true;
    }

    void MeshRepulsionEngine::updateIntersectedPositions()
    {
        ++m_stepCounter;
        std::cout << "[CGAL detection] updateIntersectedPositions() called, step=" << m_stepCounter << std::endl;

        if (!d_enableCgalDetection.getValue())
        {
            return;
        }

        if (!l_masterState.get() || !l_slaveState.get() || !l_masterTopology.get() || !l_slaveTopology.get())
        {
            msg_error() << "MeshRepulsionEngine links became invalid during simulation.";
            return;
        }

        sofa::helper::ReadAccessor<VecCoord> masterVertices = l_masterState.get()->read(sofa::core::vec_id::read_access::position)->getValue();
        sofa::helper::ReadAccessor<VecCoord> slaveVertices = l_slaveState.get()->read(sofa::core::vec_id::read_access::position)->getValue();

        auto* masterTopology = l_masterTopology.get();
        auto* slaveTopology = l_slaveTopology.get();

        if (!m_masterCgalMesh || d_rebuildMasterEveryStep.getValue())
        {
            if (!rebuildMasterCgalMesh(masterVertices))
            {
                return;
            }
        }

        CgalSurfaceMesh slaveCgalMesh;
        std::string slaveBuildWarning;
        const bool slaveMeshOk = buildSurfaceMeshFromSofa(slaveVertices, slaveTopology, slaveCgalMesh, slaveBuildWarning);
        if (!slaveMeshOk)
        {
            msg_warning() << "Could not build slave CGAL surface mesh: " << slaveBuildWarning;
        }

        CGAL::Side_of_triangle_mesh<CgalSurfaceMesh, Kernel> insideTester(*m_masterCgalMesh);

        std::size_t insideCount = 0;
        std::size_t boundaryCount = 0;
        std::size_t outsideCount = 0;

        for (const Coord& p : slaveVertices)
        {
            const auto side = insideTester(toCgalPoint(p));
            if (side == CGAL::ON_BOUNDED_SIDE)
            {
                ++insideCount;
            }
            else if (side == CGAL::ON_BOUNDARY)
            {
                ++boundaryCount;
            }
            else
            {
                ++outsideCount;
            }
        }

        const auto masterTriangleCount = static_cast<unsigned int>(masterTopology->getNbTriangles());
        const auto slaveTriangleCount = static_cast<unsigned int>(slaveTopology->getNbTriangles());
        const auto slaveCgalFaceCount = static_cast<unsigned int>(slaveMeshOk ? slaveCgalMesh.number_of_faces() : 0);

        d_lastStep.setValue(static_cast<unsigned int>(m_stepCounter));
        d_lastMasterVertexCount.setValue(static_cast<unsigned int>(masterVertices.size()));
        d_lastMasterTriangleCount.setValue(masterTriangleCount);
        d_lastSlaveVertexCount.setValue(static_cast<unsigned int>(slaveVertices.size()));
        d_lastSlaveTriangleCount.setValue(slaveTriangleCount);
        d_lastInsideCount.setValue(static_cast<unsigned int>(insideCount));
        d_lastBoundaryCount.setValue(static_cast<unsigned int>(boundaryCount));
        d_lastOutsideCount.setValue(static_cast<unsigned int>(outsideCount));
        d_lastSlaveCgalFaceCount.setValue(slaveCgalFaceCount);

        const unsigned int logEvery = std::max(1u, d_logEveryNSteps.getValue());
        if ((m_stepCounter % logEvery) == 0)
        {
            std::ostringstream oss;
            oss << "[CGAL detection] step=" << m_stepCounter
                << " masterVertices=" << masterVertices.size()
                << " masterTriangles=" << masterTriangleCount
                << " slaveVertices=" << slaveVertices.size()
                << " slaveTriangles=" << slaveTriangleCount
                << " inside=" << insideCount
                << " boundary=" << boundaryCount
                << " outside=" << outsideCount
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
                    csv << "step,masterVertices,masterTriangles,slaveVertices,slaveTriangles,inside,boundary,outside,slaveCgalFaces\n";
                }
                csv << m_stepCounter << ','
                    << masterVertices.size() << ','
                    << masterTriangleCount << ','
                    << slaveVertices.size() << ','
                    << slaveTriangleCount << ','
                    << insideCount << ','
                    << boundaryCount << ','
                    << outsideCount << ','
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

        if (sofa::core::objectmodel::KeypressedEvent::checkEventType(event))
        {
            auto* ev = dynamic_cast<sofa::core::objectmodel::KeypressedEvent*>(event);
            if (ev)
            {
                std::cout << " KeypressedEvent received: " << ev->getKey() << std::endl;
            }
        }
        else if (sofa::simulation::AnimateEndEvent::checkEventType(event))
        {
            std::cout << " AnimateEndEvent received" << std::endl;
            updateIntersectedPositions();
        }
    }

    void MeshRepulsionEngine::draw(const core::visual::VisualParams*)
    {
        //if (m_mapPositionIds.empty() || d_drawInterpolation.getValue() == false)
        //    return;

        //const auto stateLifeCycle = vparams->drawTool()->makeStateLifeCycle();
        //vparams->drawTool()->setLightingEnabled(false);
        //sofa::helper::ReadAccessor< Data< type::vector< Vec3 > > > fullPositions = d_inputPositions;
        //sofa::helper::ReadAccessor< Data< type::vector< Vec3 > > > mapPositions = d_mapPositions;

        //std::vector<sofa::type::Vec3> vertices;
        //std::vector<sofa::type::RGBAColor> colors;

        //if (m_mapPositionIds.size() == fullPositions.size())
        //{
        //    for (unsigned int i = 0; i < fullPositions.size(); ++i)
        //    {
        //        vertices.emplace_back(fullPositions[i]);
        //        vertices.emplace_back(mapPositions[m_mapPositionIds[i]]);
        //        colors.emplace_back(m_mapColors[i]);
        //    }
        //}
        //else
        //{
        //    for (unsigned int i = 0; i < fullPositions.size(); ++i)
        //    {
        //        for (unsigned int j = 0; j < 3; ++j)
        //        {
        //            vertices.emplace_back(fullPositions[i]);
        //            vertices.emplace_back(mapPositions[m_mapPositionIds[i * 3 + j]]);
        //            colors.emplace_back(m_mapColors[i]);
        //        }
        //    }
        //}

        //vparams->drawTool()->drawLines(vertices, 1, colors);
    }

} // namespace cgal
