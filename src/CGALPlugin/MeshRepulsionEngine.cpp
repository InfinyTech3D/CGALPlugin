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

#include <sofa/geometry/Triangle.h>
#include <sofa/simulation/Node.h>

namespace cgal
{

using namespace sofa;
using namespace sofa::defaulttype;
using namespace sofa::helper;

void registerMeshRepulsionEngine(sofa::core::ObjectFactory* factory)
{
    factory->registerObjects(sofa::core::ObjectRegistrationData("MeshRepulsionEngine engine description to complete")
        .add< MeshRepulsionEngine >());
}


MeshRepulsionEngine::MeshRepulsionEngine()
    : l_masterState(initLink("masterState", "link to the mechanical state of the tool, if not set, manager will search for a MechanicalState with tag: AngioToolState."))
	, l_slaveState(initLink("slaveState", "link to the mechanical state of the balloon, if not set, manager will search for a MechanicalState with tag: BalloonState."))
    , l_masterTopology(initLink("masterTopology", "link to the mechanical state of the balloon, if not set, manager will search for a MechanicalState with tag: BalloonState."))
    , l_slaveTopology(initLink("slaveTopology", "link to the mechanical state of the balloon, if not set, manager will search for a MechanicalState with tag: BalloonState."))

    //: d_inputPositions(initData(&d_inputPositions, "inputPositions", "Indices of the points on the first model"))
    //, d_mapPositions(initData(&d_mapPositions, "mapPositions", "Indices of the points on the second model"))
    //, d_mapTexCoords(initData(&d_mapTexCoords, "mapTexCoords", "Indices of the points on the second model"))
    //, d_radius(initData(&d_radius, (SReal)1, "radius", "Radius to search corresponding fixed point"))
    //, d_useInterpolation(initData(&d_useInterpolation, false, "useInterpolation", "Radius to search corresponding fixed point"))    
    //, d_drawInterpolation(initData(&d_drawInterpolation, false, "drawInterpolation", "Radius to search corresponding fixed point"))
    //, d_outputTexCoords(initData(&d_outputTexCoords, "outputTexCoords", "Radius to search corresponding fixed point"))
{
    f_listening.setValue(true);
}

MeshRepulsionEngine::~MeshRepulsionEngine()
{
}


void MeshRepulsionEngine::init()
{

    // need to add check here if link to the mechanicalObject are correct
    // if not put : sofa::core::objectmodel::BaseObject::d_componentState.setValue(sofa::core::objectmodel::ComponentState::Invalid);
    sofa::core::objectmodel::BaseObject::d_componentState.setValue(sofa::core::objectmodel::ComponentState::Valid);
}


void MeshRepulsionEngine::doUpdate()
{
    std::cout << "call MeshRepulsionEngine::doUpdate()" << std::endl;


}


void MeshRepulsionEngine::updateIntersectedPositions()
{
    std::cout << "call MeshRepulsionEngine::updateIntersectedPositions()" << std::endl;

    // get access to the meshes:
    sofa::helper::ReadAccessor<VecCoord> masterVertices = l_masterState.get()->read(sofa::core::vec_id::read_access::restPosition)->getValue();
    sofa::helper::WriteAccessor<Data<VecCoord> > slaveVertices = *l_slaveState.get()->write(sofa::core::vec_id::write_access::position);

    std::cout << "number of vertices for the master mesh: " << masterVertices.size() << std::endl;
    std::cout << "number of vertices for the slave mesh: " << slaveVertices.size() << std::endl;

    sofa::core::topology::BaseMeshTopology* _masterTopology = l_masterTopology.get();
    sofa::core::topology::BaseMeshTopology* _slaveTopology = l_slaveTopology.get();

    std::cout << "number of triangles for the master mesh: " << _masterTopology->getNbTriangles() << std::endl;
    std::cout << "number of triangles for the slave mesh: " << _slaveTopology->getNbTriangles() << std::endl;


    // CGAL tambouille here and push vertices in slaveVertices which is in write mode
}


void MeshRepulsionEngine::handleEvent(sofa::core::objectmodel::Event* event)
{
    if (d_componentState.getValue() != sofa::core::objectmodel::ComponentState::Valid)
        return;

    if (sofa::core::objectmodel::KeypressedEvent::checkEventType(event))
    {
        sofa::core::objectmodel::KeypressedEvent* ev = dynamic_cast<sofa::core::objectmodel::KeypressedEvent*>(event);
        if (ev->getKey() == 'D')
        {
           // do something if ctrl + D is pressed
        }
    }
    else if (sofa::simulation::AnimateEndEvent::checkEventType(event))
    {
        // will be called at the end of each animation step. The idea is to move point here and at next step SOFA will move the rest of the mesh using the solver
		updateIntersectedPositions();

    }
}




void MeshRepulsionEngine::draw(const core::visual::VisualParams* vparams)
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


} //namespace cgal
