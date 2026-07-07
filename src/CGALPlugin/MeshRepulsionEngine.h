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
#pragma once

#include <CGALPlugin/config.h>

#include <sofa/core/DataEngine.h>
#include <sofa/defaulttype/VecTypes.h>
#include <sofa/core/objectmodel/Data.h>
#include <sofa/core/topology/BaseMeshTopology.h>
#include <sofa/core/behavior/MechanicalState.h>

#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/AABB_tree.h>
#include <CGAL/AABB_traits.h>
#include <CGAL/AABB_face_graph_triangle_primitive.h>

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

namespace cgal
{

    using sofa::type::Vec3;

    /**
     * @brief SOFA/CGAL bridge used to detect and progressively push slave vertices out of a master mesh.
     *
     * PR01 validated the detection bridge only.
     * PR02 Push slave vertices outside of the master object.
     *
     */
    class SOFA_CGALPLUGIN_API MeshRepulsionEngine : public sofa::core::DataEngine
    {
    public:
        SOFA_CLASS(MeshRepulsionEngine, sofa::core::DataEngine);

        using DataTypes = sofa::defaulttype::Vec3Types;
        using Coord = DataTypes::Coord;
        using VecCoord = DataTypes::VecCoord;
        using BaseLink = sofa::core::objectmodel::BaseLink;

        using Kernel = CGAL::Exact_predicates_inexact_constructions_kernel;
        using CgalPoint = Kernel::Point_3;
        using CgalVector = Kernel::Vector_3;
        using CgalSurfaceMesh = CGAL::Surface_mesh<CgalPoint>;
        using CgalAabbPrimitive = CGAL::AABB_face_graph_triangle_primitive<CgalSurfaceMesh>;
        using CgalAabbTraits = CGAL::AABB_traits<Kernel, CgalAabbPrimitive>;
        using CgalAabbTree = CGAL::AABB_tree<CgalAabbTraits>;

        MeshRepulsionEngine();
        ~MeshRepulsionEngine() override;

        void init() override;
        void bwdInit() override;
        void doUpdate() override;

        void handleEvent(sofa::core::objectmodel::Event* event) override;

        void draw(const sofa::core::visual::VisualParams* vparams) override;

    protected:
        void updateIntersectedPositions();

    private:
        static CgalPoint toCgalPoint(const Coord& p);
        static double squaredNorm(const CgalVector& v);
        static double norm(const CgalVector& v);

        bool buildSurfaceMeshFromSofa(
            const VecCoord& positions,
            sofa::core::topology::BaseMeshTopology* topology,
            CgalSurfaceMesh& outputMesh,
            std::string& errorMessage) const;

        bool rebuildMasterCgalStructures(const VecCoord& masterVertices);
        bool computeRepulsionMove(const Coord& currentPosition, Coord& movedPosition, double& appliedDisplacement) const;

    public:
        sofa::core::objectmodel::SingleLink<MeshRepulsionEngine, sofa::core::behavior::MechanicalState<sofa::defaulttype::Vec3Types>, BaseLink::FLAG_STOREPATH | BaseLink::FLAG_STRONGLINK> l_masterState;
        sofa::core::objectmodel::SingleLink<MeshRepulsionEngine, sofa::core::topology::BaseMeshTopology, BaseLink::FLAG_STOREPATH | BaseLink::FLAG_STRONGLINK> l_masterTopology;

        sofa::core::objectmodel::SingleLink<MeshRepulsionEngine, sofa::core::behavior::MechanicalState<sofa::defaulttype::Vec3Types>, BaseLink::FLAG_STOREPATH | BaseLink::FLAG_STRONGLINK> l_slaveState;
        sofa::core::objectmodel::SingleLink<MeshRepulsionEngine, sofa::core::topology::BaseMeshTopology, BaseLink::FLAG_STOREPATH | BaseLink::FLAG_STRONGLINK> l_slaveTopology;

        // Detection controls.
        sofa::core::objectmodel::Data<bool> d_enableCgalDetection;
        sofa::core::objectmodel::Data<bool> d_rebuildMasterEveryStep;
        sofa::core::objectmodel::Data<unsigned int> d_logEveryNSteps;
        sofa::core::objectmodel::Data<bool> d_runDetectionAtInit;
        sofa::core::objectmodel::Data<bool> d_logAsWarning;

        // CSV diagnostics.
        sofa::core::objectmodel::Data<bool> d_writeCsv;
        sofa::core::objectmodel::Data<std::string> d_csvFilePath;

        // Local position update controls.
        sofa::core::objectmodel::Data<bool> d_enablePositionUpdate;
        sofa::core::objectmodel::Data<double> d_safetyDistance;
        sofa::core::objectmodel::Data<double> d_maxStep;
        sofa::core::objectmodel::Data<double> d_alpha;
        sofa::core::objectmodel::Data<unsigned int> d_maxMovedVerticesPerStep;
        sofa::core::objectmodel::Data<bool> d_updateRestPosition;
        sofa::core::objectmodel::Data<bool> d_rejectIfInsideIncreases;
        sofa::core::objectmodel::Data<unsigned int> d_maxCorrectionSteps;

        //  Computed values visible in the SOFA's panel.
        sofa::core::objectmodel::Data<unsigned int> d_lastStep;
        sofa::core::objectmodel::Data<unsigned int> d_lastMasterVertexCount;
        sofa::core::objectmodel::Data<unsigned int> d_lastMasterTriangleCount;
        sofa::core::objectmodel::Data<unsigned int> d_lastSlaveVertexCount;
        sofa::core::objectmodel::Data<unsigned int> d_lastSlaveTriangleCount;
        sofa::core::objectmodel::Data<unsigned int> d_lastInsideCount;
        sofa::core::objectmodel::Data<unsigned int> d_lastBoundaryCount;
        sofa::core::objectmodel::Data<unsigned int> d_lastOutsideCount;
        sofa::core::objectmodel::Data<unsigned int> d_lastSlaveCgalFaceCount;

        // Correction values.
        sofa::core::objectmodel::Data<unsigned int> d_lastInsideBeforeCount;
        sofa::core::objectmodel::Data<unsigned int> d_lastInsideAfterCount;
        sofa::core::objectmodel::Data<unsigned int> d_lastMovedCount;
        sofa::core::objectmodel::Data<double> d_lastMaxAppliedDisplacement;
        sofa::core::objectmodel::Data<double> d_lastMeanAppliedDisplacement;

    private:
        std::unique_ptr<CgalSurfaceMesh> m_masterCgalMesh;
        std::unique_ptr<CgalAabbTree> m_masterAabbTree;
        CgalPoint m_masterCentroid = CgalPoint(0.0, 0.0, 0.0);
        bool m_hasMasterCentroid = false;
        std::size_t m_stepCounter = 0;
    };

}
