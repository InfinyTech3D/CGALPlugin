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

namespace cgal
{

using sofa::type::Vec3;

/** Attach given pair of particles, projecting the positions of the second particles to the first ones.
*/
class SOFA_CGALPLUGIN_API MeshRepulsionEngine : public sofa::core::DataEngine
{
public:
    SOFA_CLASS(MeshRepulsionEngine, sofa::core::DataEngine);

    using DataTypes = sofa::defaulttype::Vec3Types;
    using Coord = DataTypes::Coord;
    using VecCoord = DataTypes::VecCoord;
    using BaseLink = sofa::core::objectmodel::BaseLink;

    MeshRepulsionEngine();
    ~MeshRepulsionEngine() override;

    void init() override;
    void doUpdate() override;

    void handleEvent(sofa::core::objectmodel::Event* event) override;

    void draw(const sofa::core::visual::VisualParams* vparams) override;

protected:
    void updateIntersectedPositions();

public:
    /// Inputs Data
    //Data< type::vector< Vec3 > > d_inputPositions; ///< Full mesh position
    //Data< type::vector< Vec3 > > d_mapPositions; ///< Surface mesh position
    //Data< type::vector<sofa::type::Vec2> > d_mapTexCoords; ///< Surface mesh texcoords


    sofa::core::objectmodel::SingleLink< MeshRepulsionEngine, sofa::core::behavior::MechanicalState<sofa::defaulttype::Vec3Types>, BaseLink::FLAG_STOREPATH | BaseLink::FLAG_STRONGLINK> l_masterState;
    sofa::core::objectmodel::SingleLink<MeshRepulsionEngine, sofa::core::topology::BaseMeshTopology, BaseLink::FLAG_STOREPATH | BaseLink::FLAG_STRONGLINK> l_masterTopology;


    sofa::core::objectmodel::SingleLink< MeshRepulsionEngine, sofa::core::behavior::MechanicalState<sofa::defaulttype::Vec3Types>, BaseLink::FLAG_STOREPATH | BaseLink::FLAG_STRONGLINK> l_slaveState;
    sofa::core::objectmodel::SingleLink<MeshRepulsionEngine, sofa::core::topology::BaseMeshTopology, BaseLink::FLAG_STOREPATH | BaseLink::FLAG_STRONGLINK> l_slaveTopology;
    
private:
   // std::vector<Index> m_mapPositionIds; ///< vector to store map position Id per position from full mesh. (same size as @d_inputPositions)
  //  std::vector<sofa::type::RGBAColor> m_mapColors; ///< vector to store color to draw the mapping per position from full mesh. (same size as @d_inputPositions)    
};

} //namespace cgal
