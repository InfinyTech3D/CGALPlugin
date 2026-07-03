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
#include <vector>
#include <sofa/core/topology/BaseMeshTopology.h>
#include <sofa/core/behavior/MechanicalState.h>

#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>

#include <cstddef>
#include <memory>
#include <string>

namespace cgal
{

    using sofa::type::Vec3;

    /*
        TODO: Attach given pair of particles, projecting the positions of the second particles to the first ones.
    */

    /**
        * @brief SOFA/CGAL bridge used to detect.
        *
        * reads master/slave MechanicalState and BaseMeshTopology from the scene;
        * converts the master surface topology to a CGAL::Surface_mesh;
        * converts the slave surface topology to a CGAL::Surface_mesh for validation/debug;
        * counts slave vertices inside/on/outside the master using CGAL::Side_of_triangle_mesh;
        * does not move any point yet.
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
        using CgalSurfaceMesh = CGAL::Surface_mesh<CgalPoint>;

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

        bool buildSurfaceMeshFromSofa(
            const VecCoord& positions,
            sofa::core::topology::BaseMeshTopology* topology,
            CgalSurfaceMesh& outputMesh,
            std::string& errorMessage) const;

        bool rebuildMasterCgalMesh(const VecCoord& masterVertices);

    public:
        //  Inputs Data
        //  Data< type::vector< Vec3 > > d_inputPositions; ///< Full mesh position
        //  Data< type::vector< Vec3 > > d_mapPositions; ///< Surface mesh position
        //  Data< type::vector<sofa::type::Vec2> > d_mapTexCoords; ///< Surface mesh texcoords

        sofa::core::objectmodel::SingleLink<MeshRepulsionEngine, sofa::core::behavior::MechanicalState<sofa::defaulttype::Vec3Types>, BaseLink::FLAG_STOREPATH | BaseLink::FLAG_STRONGLINK> l_masterState;
        sofa::core::objectmodel::SingleLink<MeshRepulsionEngine, sofa::core::topology::BaseMeshTopology, BaseLink::FLAG_STOREPATH | BaseLink::FLAG_STRONGLINK> l_masterTopology;

        sofa::core::objectmodel::SingleLink<MeshRepulsionEngine, sofa::core::behavior::MechanicalState<sofa::defaulttype::Vec3Types>, BaseLink::FLAG_STOREPATH | BaseLink::FLAG_STRONGLINK> l_slaveState;
        sofa::core::objectmodel::SingleLink<MeshRepulsionEngine, sofa::core::topology::BaseMeshTopology, BaseLink::FLAG_STOREPATH | BaseLink::FLAG_STRONGLINK> l_slaveTopology;

        //  Enable/disable the CGAL detection bridge without removing the component from the scene.
        sofa::core::objectmodel::Data<bool> d_enableCgalDetection;

        //  Rebuild the master CGAL mesh at every step. Keep false for a fixed master.
        sofa::core::objectmodel::Data<bool> d_rebuildMasterEveryStep;

        //  Print one CGAL diagnostic line every N animation steps (1 means every step).
        sofa::core::objectmodel::Data<unsigned int> d_logEveryNSteps;

        //  Run one detection automatically after initialization, during bwdInit().
        sofa::core::objectmodel::Data<bool> d_runDetectionAtInit;

        //  Print diagnostics as warnings. Warnings are visible even when info logs are filtered.
        sofa::core::objectmodel::Data<bool> d_logAsWarning;

        //  Write diagnostics to a CSV file in the current working directory.
        sofa::core::objectmodel::Data<bool> d_writeCsv;
        sofa::core::objectmodel::Data<std::string> d_csvFilePath;

        //  Last computed values. These are visible on theEngine in the SOFA GUI data panel.
        sofa::core::objectmodel::Data<unsigned int> d_lastStep;
        sofa::core::objectmodel::Data<unsigned int> d_lastMasterVertexCount;
        sofa::core::objectmodel::Data<unsigned int> d_lastMasterTriangleCount;
        sofa::core::objectmodel::Data<unsigned int> d_lastSlaveVertexCount;
        sofa::core::objectmodel::Data<unsigned int> d_lastSlaveTriangleCount;
        sofa::core::objectmodel::Data<unsigned int> d_lastInsideCount;
        sofa::core::objectmodel::Data<unsigned int> d_lastBoundaryCount;
        sofa::core::objectmodel::Data<unsigned int> d_lastOutsideCount;
        sofa::core::objectmodel::Data<unsigned int> d_lastSlaveCgalFaceCount;

    private:
        //  std::vector<Index> m_mapPositionIds; ///< vector to store map position Id per position from full mesh. (same size as @d_inputPositions)
        //  std::vector<sofa::type::RGBAColor> m_mapColors; ///< vector to store color to draw the mapping per position from full mesh. (same size as @d_inputPositions)  
        std::unique_ptr<CgalSurfaceMesh> m_masterCgalMesh;
        std::size_t m_stepCounter = 0;
    };

} // namespace cgal
