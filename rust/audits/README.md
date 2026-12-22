# C++ declaration reviews

These counts cover only the entries in the linked audits. A header may
declare more than one class. The thermal review covers the scalar element
ChElementTetraCorot_4_P. A shared operation or a partial counterpart may
stand in for several overloads. Read the evidence column for limitations.

Each gap column counts entries marked `missing` in that field. They overlap.
A gap can describe a C++ storage or lifetime interface. An entry without
test evidence can still have an implementation.

| Header | Reviewed | Rust gaps | JavaScript gaps | No test evidence |
| --- | ---: | ---: | ---: | ---: |
| [ChGlyphs.h](ChGlyphs.h.tsv) | 20 | 7 | 7 | 7 |
| [ChVisualShapeLine.h](ChVisualShapeLine.h.tsv) | 15 | 11 | 11 | 11 |
| [ChVisualShapePath.h](ChVisualShapePath.h.tsv) | 13 | 9 | 9 | 9 |
| [ChVisualShapeSurface.h](ChVisualShapeSurface.h.tsv) | 16 | 7 | 7 | 7 |
| [ChVisualShapeTriangleMesh.h](ChVisualShapeTriangleMesh.h.tsv) | 21 | 11 | 11 | 11 |
| [ChCollisionShapeConvexHull.h](ChCollisionShapeConvexHull.h.tsv) | 9 | 3 | 3 | 3 |
| [ChCollisionSystem.h](ChCollisionSystem.h.tsv) | 57 | 20 | 20 | 20 |
| [ChCollisionUtilsBullet.h](ChCollisionUtilsBullet.h.tsv) | 12 | 0 | 0 | 0 |
| [ChAlignedAllocator.h](ChAlignedAllocator.h.tsv) | 39 | 39 | 39 | 39 |
| [ChApiCE.h](ChApiCE.h.tsv) | 2 | 2 | 2 | 2 |
| [ChBezierCurve.h](ChBezierCurve.h.tsv) | 25 | 0 | 0 | 0 |
| [ChChrono.h](ChChrono.h.tsv) | 2 | 0 | 2 | 2 |
| [ChClassFactory.h](ChClassFactory.h.tsv) | 116 | 35 | 35 | 35 |
| [ChCoordsys.h](ChCoordsys.h.tsv) | 49 | 0 | 0 | 0 |
| [ChCubicSpline.h](ChCubicSpline.h.tsv) | 7 | 0 | 0 | 0 |
| [ChDataPath.h](ChDataPath.h.tsv) | 9 | 0 | 0 | 0 |
| [ChFrame.h](ChFrame.h.tsv) | 65 | 0 | 0 | 1 |
| [ChFrameMoving.h](ChFrameMoving.h.tsv) | 72 | 0 | 0 | 1 |
| [ChMatrix.h](ChMatrix.h.tsv) | 37 | 8 | 8 | 8 |
| [ChMatrix33.h](ChMatrix33.h.tsv) | 36 | 1 | 1 | 1 |
| [ChMatrixEigenExtensions.h](ChMatrixEigenExtensions.h.tsv) | 8 | 0 | 0 | 0 |
| [ChMatrixMBD.h](ChMatrixMBD.h.tsv) | 31 | 0 | 0 | 0 |
| [ChPlatform.h](ChPlatform.h.tsv) | 9 | 9 | 9 | 9 |
| [ChQuadrature.h](ChQuadrature.h.tsv) | 27 | 3 | 3 | 3 |
| [ChQuaternion.h](ChQuaternion.h.tsv) | 130 | 0 | 0 | 0 |
| [ChRandom.h](ChRandom.h.tsv) | 36 | 6 | 6 | 6 |
| [ChRealtimeStep.h](ChRealtimeStep.h.tsv) | 2 | 0 | 0 | 0 |
| [ChRotation.h](ChRotation.h.tsv) | 25 | 0 | 0 | 0 |
| [ChSparseMatrixEigenExtensions.h](ChSparseMatrixEigenExtensions.h.tsv) | 4 | 0 | 0 | 0 |
| [ChSparsityPatternLearner.h](ChSparsityPatternLearner.h.tsv) | 4 | 1 | 1 | 1 |
| [ChTemplateExpressions.h](ChTemplateExpressions.h.tsv) | 19 | 16 | 16 | 16 |
| [ChTensors.h](ChTensors.h.tsv) | 67 | 1 | 1 | 1 |
| [ChTimer.h](ChTimer.h.tsv) | 8 | 0 | 0 | 0 |
| [ChTypes.h](ChTypes.h.tsv) | 8 | 8 | 8 | 8 |
| [ChVector2.h](ChVector2.h.tsv) | 75 | 0 | 0 | 0 |
| [ChVector3.h](ChVector3.h.tsv) | 99 | 0 | 0 | 0 |
| [ChBeamSectionCosserat.h](ChBeamSectionCosserat.h.tsv) | 196 | 75 | 75 | 75 |
| [ChBeamSectionEuler.h](ChBeamSectionEuler.h.tsv) | 54 | 8 | 8 | 8 |
| [ChBeamSectionTaperedTimoshenko.h](ChBeamSectionTaperedTimoshenko.h.tsv) | 5 | 0 | 0 | 0 |
| [ChBeamSectionTaperedTimoshenkoFPM.h](ChBeamSectionTaperedTimoshenkoFPM.h.tsv) | 23 | 4 | 6 | 4 |
| [ChBuilderBeam.h](ChBuilderBeam.h.tsv) | 9 | 1 | 1 | 1 |
| [ChElementBeamEuler.h](ChElementBeamEuler.h.tsv) | 51 | 16 | 16 | 16 |
| [ChElementBeamIGA.h](ChElementBeamIGA.h.tsv) | 50 | 10 | 11 | 10 |
| [ChElementBeamTaperedTimoshenko.h](ChElementBeamTaperedTimoshenko.h.tsv) | 12 | 0 | 0 | 0 |
| [ChElementBeamTaperedTimoshenkoFPM.h](ChElementBeamTaperedTimoshenkoFPM.h.tsv) | 19 | 4 | 5 | 4 |
| [ChElementHexaCorot_20.h](ChElementHexaCorot_20.h.tsv) | 43 | 6 | 7 | 6 |
| [ChElementHexaCorot_8.h](ChElementHexaCorot_8.h.tsv) | 43 | 6 | 7 | 6 |
| [ChElementHexahedron.h](ChElementHexahedron.h.tsv) | 4 | 0 | 0 | 0 |
| [ChElementSpring.h](ChElementSpring.h.tsv) | 16 | 3 | 3 | 3 |
| [ChElementTetraCorot_4.h](ChElementTetraCorot_4.h.tsv) | 35 | 9 | 9 | 9 |
| [ChHexahedronFace.h](ChHexahedronFace.h.tsv) | 19 | 6 | 6 | 6 |
| [ChLoadsBeam.h](ChLoadsBeam.h.tsv) | 19 | 8 | 8 | 8 |
| [ChMaterialHexaANCF.h](ChMaterialHexaANCF.h.tsv) | 5 | 0 | 0 | 0 |
| [ChFunctionBase.h](ChFunctionBase.h.tsv) | 26 | 5 | 5 | 5 |
| [ChFunctionDerivative.h](ChFunctionDerivative.h.tsv) | 12 | 4 | 6 | 4 |
| [ChFunctionIntegral.h](ChFunctionIntegral.h.tsv) | 22 | 4 | 6 | 4 |
| [ChFunctionSequence.h](ChFunctionSequence.h.tsv) | 41 | 3 | 7 | 4 |
| [ChCone.h](ChCone.h.tsv) | 21 | 3 | 3 | 3 |
| [ChDelaunay2D.h](ChDelaunay2D.h.tsv) | 7 | 0 | 0 | 0 |
| [ChEllipsoid.h](ChEllipsoid.h.tsv) | 22 | 3 | 3 | 3 |
| [ChLineBezier.h](ChLineBezier.h.tsv) | 14 | 4 | 4 | 4 |
| [ChLinePoly.h](ChLinePoly.h.tsv) | 16 | 2 | 2 | 2 |
| [ChRoundedBox.h](ChRoundedBox.h.tsv) | 25 | 2 | 2 | 2 |
| [ChRoundedCylinder.h](ChRoundedCylinder.h.tsv) | 22 | 3 | 3 | 3 |
| [ChSurface.h](ChSurface.h.tsv) | 13 | 5 | 5 | 5 |
| [ChSurfaceNurbs.h](ChSurfaceNurbs.h.tsv) | 20 | 1 | 1 | 1 |
| [ChTriangle.h](ChTriangle.h.tsv) | 25 | 5 | 5 | 5 |
| [ChTriangleMeshConnected.h](ChTriangleMeshConnected.h.tsv) | 62 | 2 | 2 | 2 |
| [ChTriangleMeshSoup.h](ChTriangleMeshSoup.h.tsv) | 18 | 0 | 0 | 0 |
| [ChParticleEmitter.h](ChParticleEmitter.h.tsv) | 22 | 2 | 2 | 2 |
| [ChParticleProcessor.h](ChParticleProcessor.h.tsv) | 6 | 1 | 1 | 1 |
| [ChParticleRemover.h](ChParticleRemover.h.tsv) | 5 | 1 | 1 | 1 |
| [ChAssembly.h](ChAssembly.h.tsv) | 110 | 97 | 97 | 97 |
| [ChBody.h](ChBody.h.tsv) | 19 | 0 | 0 | 0 |
| [ChBodyAuxRef.h](ChBodyAuxRef.h.tsv) | 25 | 7 | 12 | 11 |
| [ChHydraulicActuator.h](ChHydraulicActuator.h.tsv) | 12 | 0 | 0 | 0 |
| [ChLink.h](ChLink.h.tsv) | 2 | 0 | 0 | 0 |
| [ChLinkDistance.h](ChLinkDistance.h.tsv) | 37 | 2 | 2 | 2 |
| [ChLinkLimit.h](ChLinkLimit.h.tsv) | 40 | 33 | 33 | 33 |
| [ChLinkLock.h](ChLinkLock.h.tsv) | 130 | 110 | 115 | 110 |
| [ChLinkMarkers.h](ChLinkMarkers.h.tsv) | 32 | 25 | 25 | 25 |
| [ChLinkMate.h](ChLinkMate.h.tsv) | 12 | 7 | 7 | 7 |
| [ChLinkMotorRotationTorque.h](ChLinkMotorRotationTorque.h.tsv) | 12 | 5 | 5 | 5 |
| [ChLinkRSDA.h](ChLinkRSDA.h.tsv) | 33 | 15 | 15 | 15 |
| [ChLinkRevolute.h](ChLinkRevolute.h.tsv) | 24 | 6 | 11 | 7 |
| [ChLinkTSDA.h](ChLinkTSDA.h.tsv) | 64 | 51 | 51 | 51 |
| [ChMarker.h](ChMarker.h.tsv) | 37 | 12 | 16 | 11 |
| [ChProximityContainer.h](ChProximityContainer.h.tsv) | 19 | 4 | 4 | 4 |
| [ChShaft.h](ChShaft.h.tsv) | 62 | 10 | 10 | 10 |
| [ChShaftBodyConstraint.h](ChShaftBodyConstraint.h.tsv) | 62 | 8 | 8 | 8 |
| [ChShaftsAppliedTorque.h](ChShaftsAppliedTorque.h.tsv) | 9 | 3 | 3 | 3 |
| [ChShaftsClutch.h](ChShaftsClutch.h.tsv) | 41 | 11 | 11 | 11 |
| [ChShaftsCouple.h](ChShaftsCouple.h.tsv) | 16 | 4 | 4 | 4 |
| [ChShaftsGear.h](ChShaftsGear.h.tsv) | 37 | 8 | 8 | 8 |
| [ChShaftsGearbox.h](ChShaftsGearbox.h.tsv) | 32 | 8 | 8 | 8 |
| [ChShaftsGearboxAngled.h](ChShaftsGearboxAngled.h.tsv) | 35 | 9 | 9 | 9 |
| [ChShaftsMotor.h](ChShaftsMotor.h.tsv) | 13 | 4 | 4 | 4 |
| [ChShaftsMotorLoad.h](ChShaftsMotorLoad.h.tsv) | 12 | 3 | 3 | 3 |
| [ChShaftsMotorPosition.h](ChShaftsMotorPosition.h.tsv) | 28 | 8 | 8 | 8 |
| [ChShaftsMotorSpeed.h](ChShaftsMotorSpeed.h.tsv) | 43 | 7 | 7 | 7 |
| [ChShaftsPlanetary.h](ChShaftsPlanetary.h.tsv) | 40 | 12 | 12 | 12 |
| [ChShaftsThermalEngine.h](ChShaftsThermalEngine.h.tsv) | 12 | 3 | 3 | 3 |
| [ChShaftsTorque.h](ChShaftsTorque.h.tsv) | 12 | 5 | 5 | 5 |
| [ChShaftsTorqueConverter.h](ChShaftsTorqueConverter.h.tsv) | 26 | 3 | 3 | 3 |
| [ChShaftsTorsionSpring.h](ChShaftsTorsionSpring.h.tsv) | 11 | 3 | 3 | 3 |
| [ChSystem.h](ChSystem.h.tsv) | 51 | 0 | 0 | 0 |
| [ChSystemSMC.h](ChSystemSMC.h.tsv) | 26 | 9 | 9 | 9 |
| [ChIterativeSolverVI.h](ChIterativeSolverVI.h.tsv) | 18 | 5 | 5 | 5 |
| [ChKRMBlock.h](ChKRMBlock.h.tsv) | 14 | 1 | 1 | 1 |
| [ChSolverADMM.h](ChSolverADMM.h.tsv) | 34 | 1 | 1 | 1 |
| [ChSolverAPGD.h](ChSolverAPGD.h.tsv) | 5 | 0 | 0 | 0 |
| [ChSolverBB.h](ChSolverBB.h.tsv) | 11 | 0 | 0 | 0 |
| [ChSolverLumped.h](ChSolverLumped.h.tsv) | 8 | 0 | 0 | 0 |
| [ChSolverLumpedPSOR.h](ChSolverLumpedPSOR.h.tsv) | 5 | 0 | 0 | 0 |
| [ChSolverPJacobi.h](ChSolverPJacobi.h.tsv) | 5 | 0 | 0 | 0 |
| [ChSolverPSOR.h](ChSolverPSOR.h.tsv) | 5 | 0 | 0 | 0 |
| [ChSystemDescriptor.h](ChSystemDescriptor.h.tsv) | 51 | 1 | 1 | 1 |
| [ChVariables.h](ChVariables.h.tsv) | 19 | 2 | 2 | 2 |
| [ChVariablesGeneric.h](ChVariablesGeneric.h.tsv) | 10 | 1 | 1 | 1 |
| [ChVariablesGenericDiagonalMass.h](ChVariablesGenericDiagonalMass.h.tsv) | 9 | 1 | 1 | 1 |
| [ChAssemblyAnalysis.h](ChAssemblyAnalysis.h.tsv) | 21 | 1 | 1 | 1 |
| [ChIntegrable.h](ChIntegrable.h.tsv) | 46 | 2 | 2 | 2 |
| [ChState.h](ChState.h.tsv) | 23 | 0 | 0 | 0 |
| [ChStaticAnalysis.h](ChStaticAnalysis.h.tsv) | 46 | 4 | 4 | 4 |
| [ChTimestepperExplicit.h](ChTimestepperExplicit.h.tsv) | 52 | 7 | 7 | 7 |
| [ChTimestepperHHT.h](ChTimestepperHHT.h.tsv) | 13 | 1 | 1 | 1 |
| [ChTimestepperImplicit.h](ChTimestepperImplicit.h.tsv) | 81 | 6 | 6 | 6 |
| [ChOpenMP.h](ChOpenMP.h.tsv) | 5 | 0 | 0 | 0 |
| [ChProfiler.h](ChProfiler.h.tsv) | 40 | 4 | 4 | 4 |
| [ChIrrNodeShape.h](ChIrrNodeShape.h.tsv) | 5 | 3 | 3 | 3 |
| [M113_BrakeShafts.h](M113_BrakeShafts.h.tsv) | 4 | 1 | 1 | 1 |
| [M113_BrakeSimple.h](M113_BrakeSimple.h.tsv) | 3 | 1 | 1 | 1 |
| [M113_DrivelineBDS.h](M113_DrivelineBDS.h.tsv) | 6 | 1 | 1 | 1 |
| [M113_SimpleDriveline.h](M113_SimpleDriveline.h.tsv) | 3 | 1 | 1 | 1 |
| [M113_AutomaticTransmissionSimpleMap.h](M113_AutomaticTransmissionSimpleMap.h.tsv) | 4 | 1 | 1 | 1 |
| [M113_EngineSimple.h](M113_EngineSimple.h.tsv) | 5 | 1 | 1 | 1 |
| [ChMumpsEngine.h](ChMumpsEngine.h.tsv) | 20 | 12 | 12 | 12 |
| [ChSolverMumps.h](ChSolverMumps.h.tsv) | 9 | 4 | 4 | 4 |
| [ChSolverPardisoMKL.h](ChSolverPardisoMKL.h.tsv) | 13 | 10 | 10 | 10 |
| [ChParserMbsYAML.h](ChParserMbsYAML.h.tsv) | 79 | 46 | 46 | 46 |
| [ChBlender.h](ChBlender.h.tsv) | 50 | 11 | 11 | 11 |
| [ChSystem.i](ChSystem.i.tsv) | 22 | 16 | 16 | 16 |
| [ChPowertrainAssembly.h](ChPowertrainAssembly.h.tsv) | 8 | 4 | 4 | 4 |
| [FMU_WheeledVehicle.h](FMU_WheeledVehicle.h.tsv) | 14 | 4 | 4 | 4 |
| [ChAutomaticTransmissionSimpleMap.h](ChAutomaticTransmissionSimpleMap.h.tsv) | 15 | 9 | 9 | 9 |
| [ChEngineSimple.h](ChEngineSimple.h.tsv) | 12 | 4 | 4 | 4 |
| [ChDrivelineTV.h](ChDrivelineTV.h.tsv) | 8 | 2 | 2 | 2 |
| [ChTrackAssembly.h](ChTrackAssembly.h.tsv) | 51 | 21 | 21 | 21 |
| [ChTrackBrake.h](ChTrackBrake.h.tsv) | 9 | 5 | 5 | 5 |
| [ChTrackedVehicle.h](ChTrackedVehicle.h.tsv) | 52 | 37 | 37 | 37 |
| [ChTrackBrakeShafts.h](ChTrackBrakeShafts.h.tsv) | 8 | 3 | 3 | 3 |
| [ChTrackBrakeSimple.h](ChTrackBrakeSimple.h.tsv) | 8 | 3 | 3 | 3 |
| [ChSimpleTrackDriveline.h](ChSimpleTrackDriveline.h.tsv) | 10 | 3 | 3 | 3 |
| [ChTrackDrivelineBDS.h](ChTrackDrivelineBDS.h.tsv) | 17 | 4 | 4 | 4 |
| [ChSprocketSinglePin.h](ChSprocketSinglePin.h.tsv) | 8 | 2 | 2 | 2 |
| [ChTrackAssemblySinglePin.h](ChTrackAssemblySinglePin.h.tsv) | 8 | 3 | 3 | 3 |
| [ChTrackShoeSinglePin.h](ChTrackShoeSinglePin.h.tsv) | 15 | 4 | 4 | 4 |
| [ChSpindle.h](ChSpindle.h.tsv) | 7 | 2 | 2 | 2 |
| **All reviewed declarations** | 4346 | 1150 | 1185 | 1159 |

Run `node rust/check-parity.mjs --declarations > declarations.csv` to
export all entries. Update the TSV files and run `node rust/check-parity.mjs --write`
to regenerate this report. See the [source inventory](../PARITY_SOURCES.md#files-and-declarations)
for the file and area tracking rules.
