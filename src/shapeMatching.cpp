/**
 * @file shapeMatching.cpp
 * @brief ShapeMatching dynamics deformer plugin for Maya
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

class ShapeMatching : public MPxDeformerNode {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    ShapeMatching() {}
    virtual MStatus deform(MDataBlock& data, MItGeometry& itGeo, const MMatrix& localToWorldMatrix, unsigned int mIndex);
#if MAYA_API_VERSION >= 201600
    SchedulingType schedulingType() const override { return MPxNode::kSerial; }
#endif
    static void* creator();
    static MStatus initialize();

    static MTypeId id;
    static MString nodeName;
    static MObject aStartShape;
    static MObject aActive;
    static MObject aReset;
    static MObject aSlider;
    static MObject aDeltaTime;
    static MObject aStiffness;
    static MObject aAttenuation;

private:
    struct SimState {
        MatrixXd current;
        MatrixXd velocity;
        double lastSlider = 0.0;
        int lastResetVal = 0;
        bool initialized = false;
    };
    std::map<unsigned int, std::unique_ptr<SimState>> states;
    static Matrix3d rotationPart(const Matrix3d& m);
};

MTypeId ShapeMatching::id(0x00000020);
MString ShapeMatching::nodeName("shapeMatching");
MObject ShapeMatching::aStartShape;
MObject ShapeMatching::aSlider;
MObject ShapeMatching::aActive;
MObject ShapeMatching::aReset;
MObject ShapeMatching::aDeltaTime;
MObject ShapeMatching::aStiffness;
MObject ShapeMatching::aAttenuation;

void* ShapeMatching::creator() { return new ShapeMatching; }

Matrix3d ShapeMatching::rotationPart(const Matrix3d& m) {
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

MStatus ShapeMatching::deform(MDataBlock& data, MItGeometry& itGeo, const MMatrix& /*localToWorldMatrix*/, unsigned int mIndex) {
    MStatus status;
    float env = data.inputValue(envelope).asFloat();
    if (env <= 0.0f) {
        return MS::kSuccess;
    }

    MObject oStartShape = data.inputValue(aStartShape).asMesh();
    if (oStartShape.isNull()) {
        return MS::kSuccess;
    }
    MFnMesh fnStartShape(oStartShape, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    MPointArray endPoints, pts;
    itGeo.allPositions(pts);
    MPointArray origPts = pts;
    fnStartShape.getPoints(endPoints);

    double sliderVal = static_cast<double>(data.inputValue(aSlider).asFloat());
    bool active = data.inputValue(aActive).asBool();
    int resetVal = data.inputValue(aReset).asInt();
    double delta = static_cast<double>(data.inputValue(aDeltaTime).asFloat());
    double stiffness = static_cast<double>(data.inputValue(aStiffness).asFloat());
    double attenuation = static_cast<double>(data.inputValue(aAttenuation).asFloat());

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
                     (st.current.cols() != num) || (st.velocity.cols() != num) ||
                     (sliderVal < st.lastSlider - 1e-6);
    if (needReset) {
        st.current.resize(3, num);
        st.velocity.setZero(3, num);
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

    // Time-gated stepping: advance only when slider moves forward
    if (sliderVal > st.lastSlider + 1e-6) {
        st.lastSlider = sliderVal;

        MatrixXd end(3, num);
        for (int i = 0; i < num; i++) {
            end(0, i) = endPoints[i].x;
            end(1, i) = endPoints[i].y;
            end(2, i) = endPoints[i].z;
        }

        Vector3d current_center = st.current.rowwise().mean();
        Vector3d end_center = end.rowwise().mean();

        MatrixXd curC = st.current.colwise() - current_center;
        MatrixXd endC = end.colwise() - end_center;
        // Correct orientation: moment = current * end^T maps end -> current via R * end
        Matrix3d moment = curC * endC.transpose();
        Matrix3d R = rotationPart(moment);

        st.velocity += delta * stiffness * (R * endC - curC);
        curC += delta * st.velocity;
        st.velocity *= attenuation;
        if (curC.allFinite()) {
            st.current = curC.colwise() + current_center;
        }
    }

    for (int i = 0; i < num; i++) {
        MPoint dp(st.current(0, i), st.current(1, i), st.current(2, i));
        pts[i] = origPts[i] + (dp - origPts[i]) * static_cast<double>(env);
    }
    itGeo.setAllPositions(pts);
    return MS::kSuccess;
}

MStatus ShapeMatching::initialize() {
    MFnTypedAttribute tAttr;
    MFnNumericAttribute nAttr;

    aStartShape = tAttr.create("startShape", "ss", MFnData::kMesh);
    addAttribute(aStartShape);
    attributeAffects(aStartShape, outputGeom);

    aSlider = nAttr.create("slider", "slider", MFnNumericData::kFloat, 0.0f);
    nAttr.setKeyable(true);
    addAttribute(aSlider);
    attributeAffects(aSlider, outputGeom);

    aActive = nAttr.create("active", "active", MFnNumericData::kBoolean, false);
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

    aStiffness = nAttr.create("stiffness", "stf", MFnNumericData::kFloat, 1.0f);
    nAttr.setKeyable(true);
    nAttr.setStorable(true);
    addAttribute(aStiffness);
    attributeAffects(aStiffness, outputGeom);

    aAttenuation = nAttr.create("attenuation", "att", MFnNumericData::kFloat, 0.9f);
    nAttr.setMin(0.0);
    nAttr.setMax(1.0);
    nAttr.setKeyable(true);
    nAttr.setStorable(true);
    addAttribute(aAttenuation);
    attributeAffects(aAttenuation, outputGeom);

    return MS::kSuccess;
}

MStatus initializePlugin(MObject obj) {
    MStatus status;
    MFnPlugin plugin(obj, "Shizuo KAJI", "0.3", "Any");
    status = plugin.registerNode(ShapeMatching::nodeName, ShapeMatching::id,
                                 ShapeMatching::creator, ShapeMatching::initialize,
                                 MPxNode::kDeformerNode);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    return status;
}

MStatus uninitializePlugin(MObject obj) {
    MStatus status;
    MFnPlugin plugin(obj);
    status = plugin.deregisterNode(ShapeMatching::id);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    return status;
}
