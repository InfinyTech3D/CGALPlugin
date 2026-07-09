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
#define CGALPLUGIN_MESHREPULSIONENGINE_CPP
#include <CGALPlugin/MeshRepulsionEngine.h>

#include <sofa/core/ObjectFactory.h>
#include <sofa/core/behavior/MechanicalState.h>

#include <CGAL/Side_of_triangle_mesh.h>
#include <CGAL/Polygon_mesh_processing/compute_normal.h>
#include <CGAL/boost/graph/graph_traits_Surface_mesh.h>
#include <CGAL/intersections.h>
#include <CGAL/number_utils.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <queue>
#include <set>
#include <sstream>

namespace cgal
{

    void registerMeshRepulsionEngine(sofa::core::ObjectFactory* factory)
    {
        factory->registerObjects(sofa::core::ObjectRegistrationData(
            "MeshRepulsionEngine: CGAL/SOFA repulsion ForceField with edge/face crossing support and local force spreading.")
            .add<MeshRepulsionEngine<sofa::defaulttype::Vec3Types>>());
    }

    template<class DataTypes>
    MeshRepulsionEngine<DataTypes>::MeshRepulsionEngine()
        : l_masterState(initLink("masterState", "link to the master MechanicalState"))
        , l_masterTopology(initLink("masterTopology", "link to the master BaseMeshTopology"))
        , l_slaveTopology(initLink("slaveTopology", "link to the slave BaseMeshTopology"))
        , d_stiffness(initData(&d_stiffness, Real(350), "stiffness", "Penalty stiffness of the repulsion force"))
        , d_safetyDistance(initData(&d_safetyDistance, Real(1.0), "safetyDistance", "Target gap kept beyond the master surface"))
        , d_crossingDepth(initData(&d_crossingDepth, Real(1.0), "crossingDepth", "Penalty depth used for edge/face crossing contacts even when vertices are outside the safety band"))
        , d_maxForce(initData(&d_maxForce, Real(800), "maxForce", "Clamp on per-contact force magnitude. 0 means no clamp"))
        , d_contactDamping(initData(&d_contactDamping, Real(20), "contactDamping", "Damping applied only when a contact vertex moves inward"))
        , d_neighborhoodRings(initData(&d_neighborhoodRings, static_cast<unsigned int>(1), "neighborhoodRings", "Number of topological rings receiving a fraction of the contact force"))
        , d_neighborWeight(initData(&d_neighborWeight, Real(0.35), "neighborWeight", "Weight multiplier for each propagated topological ring"))
        , d_pushInsideVertices(initData(&d_pushInsideVertices, true, "pushInsideVertices", "Push slave vertices strictly inside the master"))
        , d_pushEdgeCrossings(initData(&d_pushEdgeCrossings, true, "pushEdgeCrossings", "Push vertices of slave edges crossing the master surface"))
        , d_pushFaceCrossings(initData(&d_pushFaceCrossings, true, "pushFaceCrossings", "Push vertices of slave faces crossing the master surface"))
        , d_pushProximityVertices(initData(&d_pushProximityVertices, true, "pushProximityVertices", "Keep outside vertices away from the master inside the safety band"))
        , d_rebuildMasterEveryStep(initData(&d_rebuildMasterEveryStep, false, "rebuildMasterEveryStep", "Rebuild the master CGAL structures every step"))
        , d_logEveryNSteps(initData(&d_logEveryNSteps, static_cast<unsigned int>(10), "logEveryNSteps", "Print diagnostics every N steps"))
        , d_writeCsv(initData(&d_writeCsv, true, "writeCsv", "Write diagnostics to a CSV file"))
        , d_csvFilePath(initData(&d_csvFilePath, std::string("MeshRepulsion_PR03B_diagnostics.csv"), "csvFilePath", "CSV file path"))
        , d_lastStep(initData(&d_lastStep, static_cast<unsigned int>(0), "lastStep", "Last step index"))
        , d_lastInsideContacts(initData(&d_lastInsideContacts, static_cast<unsigned int>(0), "lastInsideContacts", "Inside contacts last step"))
        , d_lastEdgeContacts(initData(&d_lastEdgeContacts, static_cast<unsigned int>(0), "lastEdgeContacts", "Edge crossing contacts last step"))
        , d_lastFaceContacts(initData(&d_lastFaceContacts, static_cast<unsigned int>(0), "lastFaceContacts", "Face crossing contacts last step"))
        , d_lastProximityContacts(initData(&d_lastProximityContacts, static_cast<unsigned int>(0), "lastProximityContacts", "Outside safety-band contacts last step"))
        , d_lastMaxForce(initData(&d_lastMaxForce, Real(0), "lastMaxForce", "Max per-contact force magnitude last step"))
        , d_lastMeanForce(initData(&d_lastMeanForce, Real(0), "lastMeanForce", "Mean applied force magnitude last step"))
    {
    }

    template<class DataTypes>
    MeshRepulsionEngine<DataTypes>::~MeshRepulsionEngine() = default;

    template<class DataTypes>
    typename MeshRepulsionEngine<DataTypes>::CgalPoint MeshRepulsionEngine<DataTypes>::toCgalPoint(const Coord& p)
    {
        return CgalPoint(static_cast<double>(p[0]), static_cast<double>(p[1]), static_cast<double>(p[2]));
    }

    template<class DataTypes>
    double MeshRepulsionEngine<DataTypes>::norm(const CgalVector& v)
    {
        return std::sqrt(std::max(0.0, CGAL::to_double(v.squared_length())));
    }

    template<class DataTypes>
    typename MeshRepulsionEngine<DataTypes>::Deriv MeshRepulsionEngine<DataTypes>::makeDeriv(Real x, Real y, Real z)
    {
        return Deriv(x, y, z);
    }

    template<class DataTypes>
    typename MeshRepulsionEngine<DataTypes>::Real MeshRepulsionEngine<DataTypes>::derivNorm(const Deriv& v)
    {
        return static_cast<Real>(std::sqrt(static_cast<double>(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])));
    }

    template<class DataTypes>
    typename MeshRepulsionEngine<DataTypes>::Real MeshRepulsionEngine<DataTypes>::derivDot(const Deriv& a, const Deriv& b)
    {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }

    template<class DataTypes>
    typename MeshRepulsionEngine<DataTypes>::Deriv MeshRepulsionEngine<DataTypes>::derivScale(const Deriv& v, Real s)
    {
        return makeDeriv(v[0] * s, v[1] * s, v[2] * s);
    }

    template<class DataTypes>
    typename MeshRepulsionEngine<DataTypes>::Deriv MeshRepulsionEngine<DataTypes>::derivAdd(const Deriv& a, const Deriv& b)
    {
        return makeDeriv(a[0] + b[0], a[1] + b[1], a[2] + b[2]);
    }

    template<class DataTypes>
    typename MeshRepulsionEngine<DataTypes>::Deriv MeshRepulsionEngine<DataTypes>::normalizeDeriv(const Deriv& v)
    {
        const Real n = derivNorm(v);
        if (n < static_cast<Real>(1.0e-12))
            return makeDeriv(Real(0), Real(0), Real(0));
        return derivScale(v, Real(1) / n);
    }

    template<class DataTypes>
    bool MeshRepulsionEngine<DataTypes>::buildSurfaceMeshFromSofa(
        const VecCoord& positions,
        sofa::core::topology::BaseMeshTopology* topology,
        CgalSurfaceMesh& outputMesh,
        std::string& errorMessage) const
    {
        outputMesh.clear();
        errorMessage.clear();

        if (!topology) { errorMessage = "null topology"; return false; }
        if (positions.empty()) { errorMessage = "empty position vector"; return false; }

        const auto nbTriangles = topology->getNbTriangles();
        if (nbTriangles == 0) { errorMessage = "topology has no triangles"; return false; }

        std::vector<typename CgalSurfaceMesh::Vertex_index> vertexMap;
        vertexMap.reserve(positions.size());
        for (const Coord& p : positions)
            vertexMap.emplace_back(outputMesh.add_vertex(toCgalPoint(p)));

        std::size_t invalidTriangles = 0;
        std::size_t rejectedTriangles = 0;

        for (std::size_t i = 0; i < static_cast<std::size_t>(nbTriangles); ++i)
        {
            const auto tri = topology->getTriangle(i);
            const auto a = static_cast<std::size_t>(tri[0]);
            const auto b = static_cast<std::size_t>(tri[1]);
            const auto c = static_cast<std::size_t>(tri[2]);

            if (a >= positions.size() || b >= positions.size() || c >= positions.size()
                || a == b || b == c || a == c)
            {
                ++invalidTriangles;
                continue;
            }

            auto f = outputMesh.add_face(vertexMap[a], vertexMap[b], vertexMap[c]);
            if (f == CgalSurfaceMesh::null_face())
                f = outputMesh.add_face(vertexMap[a], vertexMap[c], vertexMap[b]);
            if (f == CgalSurfaceMesh::null_face())
                ++rejectedTriangles;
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

    template<class DataTypes>
    bool MeshRepulsionEngine<DataTypes>::rebuildMasterCgalStructures(const VecCoord& masterVertices)
    {
        m_masterCgalMesh = std::make_unique<CgalSurfaceMesh>();
        m_masterAabbTree.reset();
        m_insideTester.reset();
        m_hasMasterCentroid = false;

        std::string errorMessage;
        if (!buildSurfaceMeshFromSofa(masterVertices, l_masterTopology.get(), *m_masterCgalMesh, errorMessage))
        {
            msg_error() << "Could not build master CGAL mesh: " << errorMessage;
            m_masterCgalMesh.reset();
            return false;
        }
        if (!errorMessage.empty())
            msg_warning() << "Master CGAL mesh warning: " << errorMessage;

        double sx = 0.0, sy = 0.0, sz = 0.0;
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

        m_insideTester = std::make_unique<CgalInsideTester>(*m_masterCgalMesh);

        return true;
    }

    template<class DataTypes>
    void MeshRepulsionEngine<DataTypes>::rebuildSlaveNeighborhood(std::size_t vertexCount)
    {
        auto* topo = l_slaveTopology.get();
        m_vertexNeighbors.assign(vertexCount, std::vector<std::size_t>());
        m_neighborhoodVertexCount = vertexCount;

        if (!topo || vertexCount == 0)
            return;

        auto addEdge = [&](std::size_t a, std::size_t b)
            {
                if (a >= vertexCount || b >= vertexCount || a == b)
                    return;
                m_vertexNeighbors[a].push_back(b);
                m_vertexNeighbors[b].push_back(a);
            };

        const auto nbEdges = topo->getNbEdges();
        if (nbEdges > 0)
        {
            for (std::size_t e = 0; e < static_cast<std::size_t>(nbEdges); ++e)
            {
                const auto edge = topo->getEdge(e);
                addEdge(static_cast<std::size_t>(edge[0]), static_cast<std::size_t>(edge[1]));
            }
        }
        else
        {
            const auto nbTris = topo->getNbTriangles();
            for (std::size_t t = 0; t < static_cast<std::size_t>(nbTris); ++t)
            {
                const auto tri = topo->getTriangle(t);
                const auto a = static_cast<std::size_t>(tri[0]);
                const auto b = static_cast<std::size_t>(tri[1]);
                const auto c = static_cast<std::size_t>(tri[2]);
                addEdge(a, b);
                addEdge(b, c);
                addEdge(c, a);
            }
        }

        for (auto& neigh : m_vertexNeighbors)
        {
            std::sort(neigh.begin(), neigh.end());
            neigh.erase(std::unique(neigh.begin(), neigh.end()), neigh.end());
        }
    }

    template<class DataTypes>
    typename MeshRepulsionEngine<DataTypes>::Deriv MeshRepulsionEngine<DataTypes>::orientedNormalFromClosestFace(
        const CgalPoint& queryPoint,
        const CgalPoint& closestPoint,
        typename boost::graph_traits<CgalSurfaceMesh>::face_descriptor faceDescriptor) const
    {
        namespace PMP = CGAL::Polygon_mesh_processing;

        CgalVector n = PMP::compute_face_normal(faceDescriptor, *m_masterCgalMesh);
        double nNorm = norm(n);

        if (nNorm < 1.0e-12 && m_hasMasterCentroid)
        {
            n = closestPoint - m_masterCentroid;
            nNorm = norm(n);
        }
        if (nNorm < 1.0e-12)
        {
            n = queryPoint - closestPoint;
            nNorm = norm(n);
        }
        if (nNorm < 1.0e-12)
            return makeDeriv(Real(0), Real(0), Real(1));

        CgalVector u = n / nNorm;

        const double probe = std::max(1.0e-6, static_cast<double>(d_safetyDistance.getValue()) * 0.05);
        const CgalInsideTester& insideTester = *m_insideTester;
        const auto positiveSide = insideTester(closestPoint + u * probe);
        const auto negativeSide = insideTester(closestPoint - u * probe);

        if (positiveSide == CGAL::ON_BOUNDED_SIDE && negativeSide != CGAL::ON_BOUNDED_SIDE)
            u = -u;
        else if (positiveSide == negativeSide && m_hasMasterCentroid)
        {
            const CgalVector centroidToClosest = closestPoint - m_masterCentroid;
            if ((u * centroidToClosest) < 0.0)
                u = -u;
        }

        return makeDeriv(
            static_cast<Real>(CGAL::to_double(u.x())),
            static_cast<Real>(CGAL::to_double(u.y())),
            static_cast<Real>(CGAL::to_double(u.z())));
    }

    template<class DataTypes>
    void MeshRepulsionEngine<DataTypes>::mergeContact(
        std::vector<Contact>& perVertexContacts,
        std::vector<unsigned char>& hasContact,
        std::size_t vertexId,
        const Deriv& normal,
        Real depth,
        Real stiffness,
        ContactKind kind) const
    {
        if (vertexId >= perVertexContacts.size())
            return;

        const Real nNorm = derivNorm(normal);
        if (nNorm < static_cast<Real>(1.0e-12) || depth <= Real(0))
            return;

        const Deriv n = derivScale(normal, Real(1) / nNorm);

        if (!hasContact[vertexId])
        {
            Contact c;
            c.vertexId = vertexId;
            c.normal = n;
            c.depth = depth;
            c.stiffnessAlongN = stiffness;
            c.kind = kind;
            perVertexContacts[vertexId] = c;
            hasContact[vertexId] = 1;
            return;
        }

        Contact& c = perVertexContacts[vertexId];
        const Real oldDepth = c.depth;
        const Real newDepth = std::max(oldDepth, depth);
        const Deriv accumulated = derivAdd(derivScale(c.normal, oldDepth), derivScale(n, depth));
        const Deriv normalized = normalizeDeriv(accumulated);

        if (derivNorm(normalized) > static_cast<Real>(1.0e-12))
            c.normal = normalized;
        c.depth = newDepth;
        c.stiffnessAlongN = std::max(c.stiffnessAlongN, stiffness);

        if (static_cast<int>(kind) > static_cast<int>(c.kind))
            c.kind = kind;
    }

    template<class DataTypes>
    void MeshRepulsionEngine<DataTypes>::detectContacts(const VecCoord& slaveX)
    {
        m_contacts.clear();

        if (!m_masterCgalMesh || !m_masterAabbTree)
            return;

        if (m_neighborhoodVertexCount != slaveX.size())
            rebuildSlaveNeighborhood(slaveX.size());

        const Real stiffness = d_stiffness.getValue();
        const Real safety = std::max(Real(0), d_safetyDistance.getValue());
        const Real crossingDepth = std::max(Real(0), d_crossingDepth.getValue());

        std::vector<Contact> perVertexContacts(slaveX.size());
        std::vector<unsigned char> hasContact(slaveX.size(), 0);

        if (!m_insideTester)
            return;
        const CgalInsideTester& insideTester = *m_insideTester;

        if (m_isSurfaceVertex.size() != slaveX.size())
        {
            m_isSurfaceVertex.assign(slaveX.size(), 0);
            bool anySurfaceVertex = false;
            if (auto* topo = l_slaveTopology.get())
            {
                const auto nbTri = topo->getNbTriangles();
                for (std::size_t t = 0; t < static_cast<std::size_t>(nbTri); ++t)
                {
                    const auto tri = topo->getTriangle(t);
                    for (int k = 0; k < 3; ++k)
                    {
                        const auto vid = static_cast<std::size_t>(tri[k]);
                        if (vid < m_isSurfaceVertex.size())
                        {
                            m_isSurfaceVertex[vid] = 1;
                            anySurfaceVertex = true;
                        }
                    }
                }
            }
            // Fallback: without a surface topology, keep every vertex active.
            if (!anySurfaceVertex)
                m_isSurfaceVertex.assign(slaveX.size(), 1);
        }

        std::size_t insideContacts = 0;
        std::size_t edgeContacts = 0;
        std::size_t faceContacts = 0;
        std::size_t proximityContacts = 0;

        auto addContactFromPoint = [&](std::size_t vid, const CgalPoint& p, Real depth, ContactKind kind) -> bool
            {
                const auto pair = m_masterAabbTree->closest_point_and_primitive(p);
                const CgalPoint& closest = pair.first;
                const auto faceDescriptor = pair.second;
                const Deriv n = orientedNormalFromClosestFace(p, closest, faceDescriptor);
                if (derivNorm(n) < static_cast<Real>(1.0e-12))
                    return false;
                mergeContact(perVertexContacts, hasContact, vid, n, depth, stiffness, kind);
                return true;
            };

        if (d_pushInsideVertices.getValue())
        {
            for (std::size_t i = 0; i < slaveX.size(); ++i)
            {
                if (!m_isSurfaceVertex[i])
                    continue;
                const CgalPoint p = toCgalPoint(slaveX[i]);
                if (insideTester(p) == CGAL::ON_BOUNDED_SIDE)
                {
                    const CgalPoint closest = m_masterAabbTree->closest_point(p);
                    const double dist = std::sqrt(std::max(0.0, CGAL::to_double(CGAL::squared_distance(p, closest))));
                    if (addContactFromPoint(i, p, static_cast<Real>(dist) + safety, ContactKind::Inside))
                        ++insideContacts;
                }
            }
        }

        if (d_pushProximityVertices.getValue() && safety > Real(0))
        {
            for (std::size_t i = 0; i < slaveX.size(); ++i)
            {
                if (!m_isSurfaceVertex[i])
                    continue;
                const CgalPoint p = toCgalPoint(slaveX[i]);
                if (insideTester(p) == CGAL::ON_BOUNDED_SIDE)
                    continue;
                const CgalPoint closest = m_masterAabbTree->closest_point(p);
                const double dist = std::sqrt(std::max(0.0, CGAL::to_double(CGAL::squared_distance(p, closest))));
                const Real band = safety - static_cast<Real>(dist);
                if (band > Real(0))
                {
                    if (addContactFromPoint(i, p, band, ContactKind::Proximity))
                        ++proximityContacts;
                }
            }
        }

        auto* slaveTopo = l_slaveTopology.get();
        if (slaveTopo && d_pushEdgeCrossings.getValue() && slaveTopo->getNbEdges() > 0)
        {
            const auto nbEdges = slaveTopo->getNbEdges();
            for (std::size_t e = 0; e < static_cast<std::size_t>(nbEdges); ++e)
            {
                const auto edge = slaveTopo->getEdge(e);
                const std::size_t ia = static_cast<std::size_t>(edge[0]);
                const std::size_t ib = static_cast<std::size_t>(edge[1]);
                if (ia >= slaveX.size() || ib >= slaveX.size())
                    continue;

                const CgalPoint pa = toCgalPoint(slaveX[ia]);
                const CgalPoint pb = toCgalPoint(slaveX[ib]);
                const CGAL::Segment_3<Kernel> seg(pa, pb);
                if (!m_masterAabbTree->do_intersect(seg))
                    continue;

                // Fix: crossing contacts get a non-zero depth even if their endpoints are outside and far from the closest master face.
                if (addContactFromPoint(ia, pa, crossingDepth + safety, ContactKind::EdgeCrossing))
                    ++edgeContacts;
                if (addContactFromPoint(ib, pb, crossingDepth + safety, ContactKind::EdgeCrossing))
                    ++edgeContacts;
            }
        }

        if (slaveTopo && d_pushFaceCrossings.getValue() && slaveTopo->getNbTriangles() > 0)
        {
            const auto nbTris = slaveTopo->getNbTriangles();
            for (std::size_t t = 0; t < static_cast<std::size_t>(nbTris); ++t)
            {
                const auto tri = slaveTopo->getTriangle(t);
                const std::size_t i0 = static_cast<std::size_t>(tri[0]);
                const std::size_t i1 = static_cast<std::size_t>(tri[1]);
                const std::size_t i2 = static_cast<std::size_t>(tri[2]);
                if (i0 >= slaveX.size() || i1 >= slaveX.size() || i2 >= slaveX.size())
                    continue;

                const CgalPoint p0 = toCgalPoint(slaveX[i0]);
                const CgalPoint p1 = toCgalPoint(slaveX[i1]);
                const CgalPoint p2 = toCgalPoint(slaveX[i2]);
                const CGAL::Triangle_3<Kernel> triangle(p0, p1, p2);
                if (!m_masterAabbTree->do_intersect(triangle))
                    continue;

                if (addContactFromPoint(i0, p0, crossingDepth + safety, ContactKind::FaceCrossing))
                    ++faceContacts;
                if (addContactFromPoint(i1, p1, crossingDepth + safety, ContactKind::FaceCrossing))
                    ++faceContacts;
                if (addContactFromPoint(i2, p2, crossingDepth + safety, ContactKind::FaceCrossing))
                    ++faceContacts;
            }
        }

        for (std::size_t i = 0; i < perVertexContacts.size(); ++i)
        {
            if (hasContact[i])
                m_contacts.push_back(perVertexContacts[i]);
        }

        d_lastInsideContacts.setValue(static_cast<unsigned int>(insideContacts));
        d_lastEdgeContacts.setValue(static_cast<unsigned int>(edgeContacts));
        d_lastFaceContacts.setValue(static_cast<unsigned int>(faceContacts));
        d_lastProximityContacts.setValue(static_cast<unsigned int>(proximityContacts));
    }

    template<class DataTypes>
    void MeshRepulsionEngine<DataTypes>::init()
    {
        Inherit::init();

        if (!l_masterState.get() || !l_masterTopology.get())
        {
            msg_error() << "MeshRepulsionEngine needs masterState and masterTopology links.";
            this->d_componentState.setValue(sofa::core::objectmodel::ComponentState::Invalid);
            return;
        }

        if ((d_pushEdgeCrossings.getValue() || d_pushFaceCrossings.getValue()) && !l_slaveTopology.get())
        {
            msg_warning() << "Edge/face crossing detection requires slaveTopology. Falling back to vertex/proximity contacts only.";
        }

        this->d_componentState.setValue(sofa::core::objectmodel::ComponentState::Valid);
    }

    template<class DataTypes>
    void MeshRepulsionEngine<DataTypes>::bwdInit()
    {
        Inherit::bwdInit();
    }

    template<class DataTypes>
    void MeshRepulsionEngine<DataTypes>::applyDistributedForce(DataVecDeriv& f,
        const VecCoord& x,
        const VecDeriv& v,
        const Contact& contact,
        Real magnitude,
        Real& maxF,
        Real& sumF,
        std::size_t& applied) const
    {
        if (contact.vertexId >= x.size())
            return;

        sofa::helper::WriteAccessor<DataVecDeriv> force = f;

        const unsigned int rings = d_neighborhoodRings.getValue();
        const Real neighborWeight = std::max(Real(0), std::min(Real(1), d_neighborWeight.getValue()));
        const Deriv baseForce = derivScale(contact.normal, magnitude);

        std::vector<unsigned char> visited(x.size(), 0);
        std::vector<std::size_t> current;
        current.push_back(contact.vertexId);
        visited[contact.vertexId] = 1;

        Real ringWeight = Real(1);
        for (unsigned int ring = 0; ring <= rings && !current.empty(); ++ring)
        {
            std::vector<std::size_t> next;
            for (const std::size_t vid : current)
            {
                if (vid >= x.size())
                    continue;

                Deriv fi = derivScale(baseForce, ringWeight);

                // Damping only if this vertex moves opposite to the outward normal.
                if (vid < v.size())
                {
                    const Real vn = derivDot(v[vid], contact.normal);
                    if (vn < Real(0))
                    {
                        const Real dampingMag = -d_contactDamping.getValue() * vn * ringWeight;
                        fi = derivAdd(fi, derivScale(contact.normal, dampingMag));
                    }
                }

                force[vid] += fi;

                const Real fmag = derivNorm(fi);
                maxF = std::max(maxF, fmag);
                sumF += fmag;
                ++applied;

                if (ring < rings && vid < m_vertexNeighbors.size())
                {
                    for (std::size_t nb : m_vertexNeighbors[vid])
                    {
                        if (nb < x.size() && !visited[nb])
                        {
                            visited[nb] = 1;
                            next.push_back(nb);
                        }
                    }
                }
            }
            current.swap(next);
            ringWeight *= neighborWeight;
        }
    }

    template<class DataTypes>
    void MeshRepulsionEngine<DataTypes>::addForce(
        const sofa::core::MechanicalParams*,
        DataVecDeriv& f,
        const DataVecCoord& x,
        const DataVecDeriv& v)
    {
        if (this->d_componentState.getValue() != sofa::core::objectmodel::ComponentState::Valid)
            return;

        ++m_stepCounter;

        if (!l_masterState.get() || !l_masterTopology.get())
            return;

        sofa::helper::ReadAccessor<sofa::core::objectmodel::Data<VecCoord>> masterX =
            *l_masterState.get()->read(sofa::core::vec_id::read_access::position);

        if (!m_masterCgalMesh || !m_masterAabbTree || d_rebuildMasterEveryStep.getValue())
        {
            VecCoord masterCopy(masterX.begin(), masterX.end());
            if (!rebuildMasterCgalStructures(masterCopy))
                return;
        }

        const VecCoord& slaveX = x.getValue();
        const VecDeriv& slaveV = v.getValue();

        detectContacts(slaveX);

        const Real stiffness = d_stiffness.getValue();
        const Real maxForce = d_maxForce.getValue();

        Real maxF = 0;
        Real sumF = 0;
        std::size_t applied = 0;

        for (const Contact& c : m_contacts)
        {
            Real magnitude = stiffness * c.depth;
            if (maxForce > Real(0) && magnitude > maxForce)
                magnitude = maxForce;

            applyDistributedForce(f, slaveX, slaveV, c, magnitude, maxF, sumF, applied);
        }

        d_lastStep.setValue(static_cast<unsigned int>(m_stepCounter));
        d_lastMaxForce.setValue(maxF);
        d_lastMeanForce.setValue(applied > 0 ? sumF / static_cast<Real>(applied) : Real(0));

        const unsigned int logEvery = std::max(1u, d_logEveryNSteps.getValue());
        if ((m_stepCounter % logEvery) == 0)
        {
            msg_info() << "[PR03B] step=" << m_stepCounter
                << " contacts=" << m_contacts.size()
                << " inside=" << d_lastInsideContacts.getValue()
                << " edge=" << d_lastEdgeContacts.getValue()
                << " face=" << d_lastFaceContacts.getValue()
                << " proximity=" << d_lastProximityContacts.getValue()
                << " applied=" << applied
                << " maxF=" << maxF
                << " meanF=" << (applied > 0 ? sumF / static_cast<Real>(applied) : Real(0));
        }

        if (d_writeCsv.getValue())
        {
            const std::string path = d_csvFilePath.getValue();
            const bool writeHeader = (m_stepCounter == 1);
            std::ofstream csv(path, std::ios::app);
            if (csv)
            {
                if (writeHeader)
                    csv << "step,contacts,insideContacts,edgeContacts,faceContacts,proximityContacts,applied,maxForce,meanForce\n";
                csv << m_stepCounter << ','
                    << m_contacts.size() << ','
                    << d_lastInsideContacts.getValue() << ','
                    << d_lastEdgeContacts.getValue() << ','
                    << d_lastFaceContacts.getValue() << ','
                    << d_lastProximityContacts.getValue() << ','
                    << applied << ','
                    << maxF << ','
                    << (applied > 0 ? sumF / static_cast<Real>(applied) : Real(0)) << "\n";
            }
        }
    }

    template<class DataTypes>
    void MeshRepulsionEngine<DataTypes>::addDForce(
        const sofa::core::MechanicalParams* mparams,
        DataVecDeriv& df,
        const DataVecDeriv& dx)
    {
        if (this->d_componentState.getValue() != sofa::core::objectmodel::ComponentState::Valid)
            return;

        const Real kFactor = static_cast<Real>(
            sofa::core::mechanicalparams::kFactorIncludingRayleighDamping(
                mparams, this->rayleighStiffness.getValue()));

        sofa::helper::WriteAccessor<DataVecDeriv> ddf = df;
        const VecDeriv& ddx = dx.getValue();

        for (const Contact& c : m_contacts)
        {
            const std::size_t vid = c.vertexId;
            if (vid >= ddx.size())
                continue;

            const Deriv& n = c.normal;
            const Real dxn = derivDot(ddx[vid], n);
            const Deriv contrib = derivScale(n, c.stiffnessAlongN * dxn * kFactor);
            ddf[vid] -= contrib;
        }
    }

    template<class DataTypes>
    SReal MeshRepulsionEngine<DataTypes>::getPotentialEnergy(const sofa::core::MechanicalParams*, const DataVecCoord&) const {
        return 0.0;
    }

    template<class DataTypes>
    void MeshRepulsionEngine<DataTypes>::addKToMatrix(
        sofa::linearalgebra::BaseMatrix* matrix,
        SReal kFact,
        unsigned int& offset)
    {
        for (const Contact& c : m_contacts)
        {
            const std::size_t vid = c.vertexId;
            const Deriv& n = c.normal;
            const Real k = c.stiffnessAlongN;

            for (int r = 0; r < 3; ++r)
            {
                for (int col = 0; col < 3; ++col)
                {
                    const double val = -static_cast<double>(kFact)
                        * static_cast<double>(k)
                        * static_cast<double>(n[r])
                        * static_cast<double>(n[col]);
                    matrix->add(offset + 3 * vid + r, offset + 3 * vid + col, val);
                }
            }
        }
    }

    template class SOFA_CGALPLUGIN_API MeshRepulsionEngine<sofa::defaulttype::Vec3Types>;

} // namespace cgal