/*******************************************************************************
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
******************************************************************************/
#pragma once

#include <CGALPlugin/config.h>

#include <sofa/core/behavior/ForceField.h>
#include <sofa/core/behavior/MechanicalState.h>
#include <sofa/core/objectmodel/Data.h>
#include <sofa/core/topology/BaseMeshTopology.h>
#include <sofa/defaulttype/VecTypes.h>
#include <sofa/linearalgebra/BaseMatrix.h>

#include <CGAL/AABB_face_graph_triangle_primitive.h>
#include <CGAL/AABB_traits.h>
#include <CGAL/AABB_tree.h>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Side_of_triangle_mesh.h>
#include <CGAL/Surface_mesh.h>

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

namespace cgal
{

    /**
     * @brief CGAL/SOFA repulsion ForceField for pushing a slave mesh outside a master mesh.
     *
     * This version keeps the ForceField approach:
     *  - edge/face crossing contacts now generate a real force even when their vertices
     *    are outside the safety band;
     *  - contact forces can be propagated to a local topological neighborhood to better
     *    preserve the initial shape of the slave surface.
     *
     * CGAL is used only for geometric detection and contact direction. SOFA is in
     * charge of integrating the motion through mass, FEM, springs and damping.
     */
    template<class DataTypes>
    class SOFA_CGALPLUGIN_API MeshRepulsionEngine : public sofa::core::behavior::ForceField<DataTypes>
    {
    public:
        SOFA_CLASS(SOFA_TEMPLATE(MeshRepulsionEngine, DataTypes),
            SOFA_TEMPLATE(sofa::core::behavior::ForceField, DataTypes));

        using Inherit = sofa::core::behavior::ForceField<DataTypes>;
        using Real = typename DataTypes::Real;
        using Coord = typename DataTypes::Coord;
        using Deriv = typename DataTypes::Deriv;
        using VecCoord = typename DataTypes::VecCoord;
        using VecDeriv = typename DataTypes::VecDeriv;
        using DataVecCoord = sofa::core::objectmodel::Data<VecCoord>;
        using DataVecDeriv = sofa::core::objectmodel::Data<VecDeriv>;
        using BaseLink = sofa::core::objectmodel::BaseLink;

        using Kernel = CGAL::Exact_predicates_inexact_constructions_kernel;
        using CgalPoint = Kernel::Point_3;
        using CgalVector = Kernel::Vector_3;
        using CgalSurfaceMesh = CGAL::Surface_mesh<CgalPoint>;
        using CgalAabbPrimitive = CGAL::AABB_face_graph_triangle_primitive<CgalSurfaceMesh>;
        using CgalAabbTraits = CGAL::AABB_traits<Kernel, CgalAabbPrimitive>;
        using CgalAabbTree = CGAL::AABB_tree<CgalAabbTraits>;
        using CgalInsideTester = CGAL::Side_of_triangle_mesh<CgalSurfaceMesh, Kernel>;

    protected:
        MeshRepulsionEngine();
        ~MeshRepulsionEngine() override;

    public:
        void init() override;
        void bwdInit() override;

        void addForce(const sofa::core::MechanicalParams* mparams,
            DataVecDeriv& f,
            const DataVecCoord& x,
            const DataVecDeriv& v) override;

        void addDForce(const sofa::core::MechanicalParams* mparams,
            DataVecDeriv& df,
            const DataVecDeriv& dx) override;

        SReal getPotentialEnergy(const sofa::core::MechanicalParams* mparams,
            const DataVecCoord& x) const override;

        void addKToMatrix(sofa::linearalgebra::BaseMatrix* matrix,
            SReal kFact,
            unsigned int& offset) override;

    protected:
        enum class ContactKind
        {
            Inside,
            EdgeCrossing,
            FaceCrossing,
            Proximity
        };

        struct Contact
        {
            std::size_t vertexId = 0;
            Deriv normal;
            Real stiffnessAlongN = 0;
            Real depth = 0;
            ContactKind kind = ContactKind::Inside;
        };

    private:
        static CgalPoint toCgalPoint(const Coord& p);
        static double norm(const CgalVector& v);
        static Deriv makeDeriv(Real x, Real y, Real z);
        static Real derivNorm(const Deriv& v);
        static Real derivDot(const Deriv& a, const Deriv& b);
        static Deriv derivScale(const Deriv& v, Real s);
        static Deriv derivAdd(const Deriv& a, const Deriv& b);
        static Deriv normalizeDeriv(const Deriv& v);

        bool buildSurfaceMeshFromSofa(
            const VecCoord& positions,
            sofa::core::topology::BaseMeshTopology* topology,
            CgalSurfaceMesh& outputMesh,
            std::string& errorMessage) const;

        bool rebuildMasterCgalStructures(const VecCoord& masterVertices);
        void rebuildSlaveNeighborhood(std::size_t vertexCount);

        Deriv orientedNormalFromClosestFace(
            const CgalPoint& queryPoint,
            const CgalPoint& closestPoint,
            typename boost::graph_traits<CgalSurfaceMesh>::face_descriptor faceDescriptor) const;

        void detectContacts(const VecCoord& slaveX);

        void mergeContact(std::vector<Contact>& perVertexContacts,
            std::vector<unsigned char>& hasContact,
            std::size_t vertexId,
            const Deriv& normal,
            Real depth,
            Real stiffness,
            ContactKind kind) const;

        void applyDistributedForce(DataVecDeriv& f,
            const VecCoord& x,
            const VecDeriv& v,
            const Contact& contact,
            Real magnitude,
            Real& maxF,
            Real& sumF,
            std::size_t& applied) const;

    public:
        sofa::core::objectmodel::SingleLink<
            MeshRepulsionEngine<DataTypes>,
            sofa::core::behavior::MechanicalState<DataTypes>,
            BaseLink::FLAG_STOREPATH | BaseLink::FLAG_STRONGLINK> l_masterState;

        sofa::core::objectmodel::SingleLink<
            MeshRepulsionEngine<DataTypes>,
            sofa::core::topology::BaseMeshTopology,
            BaseLink::FLAG_STOREPATH | BaseLink::FLAG_STRONGLINK> l_masterTopology;

        sofa::core::objectmodel::SingleLink<
            MeshRepulsionEngine<DataTypes>,
            sofa::core::topology::BaseMeshTopology,
            BaseLink::FLAG_STOREPATH | BaseLink::FLAG_STRONGLINK> l_slaveTopology;

        // Repulsion controls.
        sofa::core::objectmodel::Data<Real> d_stiffness;
        sofa::core::objectmodel::Data<Real> d_safetyDistance;
        sofa::core::objectmodel::Data<Real> d_crossingDepth;
        sofa::core::objectmodel::Data<Real> d_maxForce;
        sofa::core::objectmodel::Data<Real> d_contactDamping;

        // Shape-preservation controls.
        sofa::core::objectmodel::Data<unsigned int> d_neighborhoodRings;
        sofa::core::objectmodel::Data<Real> d_neighborWeight;

        // Detection switches.
        sofa::core::objectmodel::Data<bool> d_pushInsideVertices;
        sofa::core::objectmodel::Data<bool> d_pushEdgeCrossings;
        sofa::core::objectmodel::Data<bool> d_pushFaceCrossings;
        sofa::core::objectmodel::Data<bool> d_pushProximityVertices;
        sofa::core::objectmodel::Data<bool> d_rebuildMasterEveryStep;

        // Diagnostics.
        sofa::core::objectmodel::Data<unsigned int> d_logEveryNSteps;
        sofa::core::objectmodel::Data<bool> d_writeCsv;
        sofa::core::objectmodel::Data<std::string> d_csvFilePath;

        sofa::core::objectmodel::Data<unsigned int> d_lastStep;
        sofa::core::objectmodel::Data<unsigned int> d_lastInsideContacts;
        sofa::core::objectmodel::Data<unsigned int> d_lastEdgeContacts;
        sofa::core::objectmodel::Data<unsigned int> d_lastFaceContacts;
        sofa::core::objectmodel::Data<unsigned int> d_lastProximityContacts;
        sofa::core::objectmodel::Data<Real> d_lastMaxForce;
        sofa::core::objectmodel::Data<Real> d_lastMeanForce;

    private:
        std::unique_ptr<CgalSurfaceMesh> m_masterCgalMesh;
        std::unique_ptr<CgalAabbTree> m_masterAabbTree;
        std::unique_ptr<CgalInsideTester> m_insideTester;
        CgalPoint m_masterCentroid = CgalPoint(0.0, 0.0, 0.0);
        bool m_hasMasterCentroid = false;

        std::vector<std::vector<std::size_t>> m_vertexNeighbors;
        std::size_t m_neighborhoodVertexCount = 0;
        std::vector<char> m_isSurfaceVertex;

        std::vector<Contact> m_contacts;
        std::size_t m_stepCounter = 0;
    };

#if !defined(CGALPLUGIN_MESHREPULSIONENGINE_CPP)
    extern template class SOFA_CGALPLUGIN_API MeshRepulsionEngine<sofa::defaulttype::Vec3Types>;
#endif

} // namespace cgal