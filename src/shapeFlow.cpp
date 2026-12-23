/**
 * @file shapeFlow.cpp
 * @brief ShapeFlow gradient-flow deformer plugin for Maya
 * @section LICENSE The MIT License
 * @section requirements: Eigen 3, Maya SDK
 * @version 0.30
 * @date 2026
 * @author Shizuo KAJI
 */

#include "mayaHeaders.h"

#include <maya/MFnPlugin.h>
#include <Eigen/Dense>
#include <Eigen/SVD>
#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <numeric>

using namespace Eigen;

class ShapeFlow : public MPxDeformerNode {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    ShapeFlow() {}
    virtual MStatus deform(MDataBlock& data, MItGeometry& itGeo, const MMatrix& localToWorldMatrix, unsigned int mIndex);
#if MAYA_API_VERSION >= 201600
    SchedulingType schedulingType() const override { return MPxNode::kSerial; }
#endif
    static void* creator();
    static MStatus initialize();

    static MTypeId id;
    static MString nodeName;
    static MObject aActive;
    static MObject aReset;
    static MObject aStartShape;
    static MObject aSlider;
    static MObject aDeltaTime;
    static MObject aShapeMatchingWeight;
    static MObject aStepSize;

private:
    struct SimState {
        MatrixXd current;
        double lastSlider = 0.0;
        int lastResetVal = 0;
        bool initialized = false;
    };
    std::map<unsigned int, std::unique_ptr<SimState>> states;
    static Matrix3d rotationPart(const Matrix3d& m);
};

MTypeId ShapeFlow::id(0x00000010);
MString ShapeFlow::nodeName("shapeFlow");
MObject ShapeFlow::aStartShape;
MObject ShapeFlow::aActive;
MObject ShapeFlow::aReset;
MObject ShapeFlow::aSlider;
MObject ShapeFlow::aDeltaTime;
MObject ShapeFlow::aShapeMatchingWeight;
MObject ShapeFlow::aStepSize;

void* ShapeFlow::creator() { return new ShapeFlow; }

Matrix3d ShapeFlow::rotationPart(const Matrix3d& m) {
    if (!m.allFinite() || m.squaredNorm() < 1e-24) {
        return Matrix3d::Identity();
    }
    JacobiSVD<Matrix3d> svd(m, ComputeFullU | ComputeFullV);
    Matrix3d U = svd.matrixU();
    Matrix3d V = svd.matrixV();
    Matrix3d sgn = Matrix3d::Identity();
    if ((U * V.transpose()).determinant() < 0.0) {
        sgn(2, 2) = -1.0;
    }
    return U * sgn * V.transpose();
}

MStatus ShapeFlow::deform(MDataBlock& data, MItGeometry& itGeo, const MMatrix& /*localToWorldMatrix*/, unsigned int mIndex) {
    MStatus status;
    float env = data.inputValue(envelope).asFloat();
    if (env <= 0.0f) {
        return MS::kSuccess;
    }

    MObject oStartShape = data.inputValue(aStartShape).asMesh();
    if (oStartShape.isNull()) {
        return MS::kSuccess;
    }
    MFnMesh fnEndShape(oStartShape, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    MPointArray endPoints, pts;
    fnEndShape.getPoints(endPoints);
    itGeo.allPositions(pts);
    MPointArray origPts = pts;

    bool active = data.inputValue(aActive).asBool();
    int resetVal = data.inputValue(aReset).asInt();
    double delta = static_cast<double>(data.inputValue(aDeltaTime).asFloat());
    double sm_weight = static_cast<double>(data.inputValue(aShapeMatchingWeight).asFloat());
    double sliderVal = static_cast<double>(data.inputValue(aSlider).asFloat());
    double stepSize = static_cast<double>(data.inputValue(aStepSize).asFloat());

    int num = static_cast<int>(pts.length());
    if (num == 0) {
        return MS::kSuccess;
    }

    auto& ptr = states[mIndex];
    if (!ptr) {
        ptr.reset(new SimState());
    }
    SimState& st = *ptr;

    bool needReset = !active || !st.initialized || (resetVal != st.lastResetVal) ||
                     (st.current.cols() != num) || (sliderVal < st.lastSlider - 1e-6);
    if (needReset) {
        st.current.resize(3, num);
        for (int i = 0; i < num; i++) {
            st.current(0, i) = pts[i].x;
            st.current(1, i) = pts[i].y;
            st.current(2, i) = pts[i].z;
        }
        st.lastResetVal = resetVal;
        st.lastSlider = sliderVal;
        st.initialized = true;
        if (!active) {
            return MS::kSuccess;
        }
    }

    if (static_cast<int>(endPoints.length()) != num) {
        return MS::kSuccess;
    }

    // Time-gated stepping with optional fixed stepSize
    if (sliderVal > st.lastSlider + 1e-6) {
        const double ds = sliderVal - st.lastSlider;
        st.lastSlider = sliderVal;

        MatrixXd end(3, num);
        for (int i = 0; i < num; i++) {
            end(0, i) = endPoints[i].x;
            end(1, i) = endPoints[i].y;
            end(2, i) = endPoints[i].z;
        }

        Vector3d end_center = end.rowwise().mean();
        MatrixXd endC = end.colwise() - end_center;
        Matrix3d EE = endC * endC.transpose();
        double reg = std::max(1e-10 * EE.trace(), 1e-12);
        Matrix3d B = (EE + reg * Matrix3d::Identity()).inverse();
        const double endNorm = endC.norm();

        const int m = (stepSize > 1e-6)
            ? std::min(200, std::max(1, static_cast<int>(std::floor(ds / stepSize + 0.5))))
            : 1;
        for (int k = 0; k < m; k++) {
            Vector3d current_center = st.current.rowwise().mean();
            MatrixXd curC = st.current.colwise() - current_center;
            Matrix3d A = curC * endC.transpose();
            Matrix3d AB = A * B;
            Matrix3d ABB = AB * B;

            MatrixXd Diff = rotationPart(AB) * endC - curC;
            MatrixXd Grad = endNorm * curC.norm() * ABB * (A.transpose() * ABB - Matrix3d::Identity()) * endC;
            // Clamp step magnitude to avoid numerical explosion on large delta
            double curScale = std::max(curC.norm(), 1.0);
            MatrixXd step = delta * (sm_weight * Diff - Grad);
            double stepNorm = step.norm();
            if (std::isfinite(stepNorm) && stepNorm > 0.5 * curScale) {
                step *= (0.5 * curScale) / stepNorm;
            }
            if (step.allFinite()) {
                st.current = (curC + step).colwise() + current_center;
            } else {
                break;
            }
        }
    }

    for (int i = 0; i < num; i++) {
        MPoint dp(st.current(0, i), st.current(1, i), st.current(2, i));
        pts[i] = origPts[i] + (dp - origPts[i]) * static_cast<double>(env);
    }
    itGeo.setAllPositions(pts);
    return MS::kSuccess;
}

MStatus ShapeFlow::initialize() {
    MFnTypedAttribute tAttr;
    MFnNumericAttribute nAttr;

    aStartShape = tAttr.create("startShape", "ss", MFnData::kMesh);
    addAttribute(aStartShape);
    attributeAffects(aStartShape, outputGeom);

    aSlider = nAttr.create("slider", "slider", MFnNumericData::kFloat, 0.0f);
    nAttr.setKeyable(true);
    addAttribute(aSlider);
    attributeAffects(aSlider, outputGeom);

    aActive = nAttr.create("active", "active", MFnNumericData::kBoolean, true);
    nAttr.setKeyable(true);
    nAttr.setStorable(true);
    addAttribute(aActive);
    attributeAffects(aActive, outputGeom);

    aReset = nAttr.create("reset", "rst", MFnNumericData::kInt, 0);
    nAttr.setStorable(false);
    nAttr.setKeyable(false);
    addAttribute(aReset);
    attributeAffects(aReset, outputGeom);

    aDeltaTime = nAttr.create("delta", "delta", MFnNumericData::kFloat, 0.01f);
    nAttr.setMin(0.0);
    nAttr.setKeyable(true);
    nAttr.setStorable(true);
    addAttribute(aDeltaTime);
    attributeAffects(aDeltaTime, outputGeom);

    aShapeMatchingWeight = nAttr.create("shapeMatching", "smw", MFnNumericData::kFloat, 5.0f);
    nAttr.setKeyable(true);
    nAttr.setStorable(true);
    addAttribute(aShapeMatchingWeight);
    attributeAffects(aShapeMatchingWeight, outputGeom);

    aStepSize = nAttr.create("stepSize", "stsz", MFnNumericData::kFloat, 0.0f);
    nAttr.setMin(0.0);
    nAttr.setKeyable(true);
    nAttr.setStorable(true);
    addAttribute(aStepSize);
    attributeAffects(aStepSize, outputGeom);

    return MS::kSuccess;
}

MStatus initializePlugin(MObject obj) {
    MStatus status;
    MFnPlugin plugin(obj, "Shizuo KAJI", "0.3", "Any");
    status = plugin.registerNode(ShapeFlow::nodeName, ShapeFlow::id,
                                 ShapeFlow::creator, ShapeFlow::initialize,
                                 MPxNode::kDeformerNode);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    return status;
}

MStatus uninitializePlugin(MObject obj) {
    MStatus status;
    MFnPlugin plugin(obj);
    status = plugin.deregisterNode(ShapeFlow::id);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    return status;
}
