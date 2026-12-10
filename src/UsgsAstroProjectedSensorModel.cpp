/** Copyright  © 2017-2022 BAE Systems Information and Electronic Systems Integration Inc.

Redistribution and use in source and binary forms, with or without modification, are permitted
provided that the following conditions are met:

1. Redistributions of source code must retain the above copyright notice, this list of conditions
and the following disclaimer.

2. Redistributions in binary form must reproduce the above copyright notice, this list of
conditions and the following disclaimer in the documentation and/or other materials provided
with the distribution.

3. Neither the name of the copyright holder nor the names of its contributors may be used to
endorse or promote products derived from this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR
IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND
FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR
CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER
IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT
OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE. **/

#include "UsgsAstroProjectedSensorModel.h"
#include "Utilities.h"
#include "VariantMap.h"
#include "Logging.h"
#include "usgscsm/ProjDbVfs.h"

#include <proj.h>

#include <csm/Error.h>
#include <nlohmann/json.hpp>

#include "ale/Util.h"

#include <cstdlib>

using json = nlohmann::json;

VariantMap variantMapFromJson(const nlohmann::json& j);
nlohmann::json jsonFromVariantMap(const VariantMap& vm);

namespace {

// PROJ cannot match the celestial-body names of two non-Earth CRSes and refuses
// the transform unless PROJ_IGNORE_CELESTIAL_BODY is set. 
class ScopedCelestialBodyOverride {
 public:
  ScopedCelestialBodyOverride() {
    // A caller-set value, of any content, always wins.
    if (getenv(NAME) != nullptr) return;
    m_applied = true;
    put("YES");
  }

  ~ScopedCelestialBodyOverride() {
    if (m_applied) clear();
  }

  ScopedCelestialBodyOverride(const ScopedCelestialBodyOverride &) = delete;
  ScopedCelestialBodyOverride &operator=(const ScopedCelestialBodyOverride &) = delete;

 private:
  static constexpr const char *NAME = "PROJ_IGNORE_CELESTIAL_BODY";

  static void put(const char *value) {
#ifdef _WIN32
    _putenv_s(NAME, value);
#else
    setenv(NAME, value, /*overwrite=*/1);
#endif
  }

  static void clear() {
#ifdef _WIN32
    _putenv_s(NAME, "");
#else
    unsetenv(NAME);
#endif
  }

  bool m_applied = false;
};

}  // namespace

const std::string UsgsAstroProjectedSensorModel::_STATE_KEYWORD[] = {
    "m_modelName",
    "m_subModelName",
    "m_imageIdentifier",
    "m_sensorName",
    "m_nLines",
    "m_nSamples",
    "m_platformFlag",
    "m_intTimeLines",
    "m_intTimeStartTimes",
    "m_intTimes",
    "m_startingEphemerisTime",
    "m_centerEphemerisTime",
    "m_detectorSampleSumming",
    "m_detectorSampleSumming",
    "m_startingDetectorSample",
    "m_startingDetectorLine",
    "m_ikCode",
    "m_focalLength",
    "m_zDirection",
    "m_distortionType",
    "m_opticalDistCoeffs",
    "m_iTransS",
    "m_iTransL",
    "m_detectorSampleOrigin",
    "m_detectorLineOrigin",
    "m_majorAxis",
    "m_minorAxis",
    "m_platformIdentifier",
    "m_sensorIdentifier",
    "m_minElevation",
    "m_maxElevation",
    "m_dtEphem",
    "m_t0Ephem",
    "m_dtQuat",
    "m_t0Quat",
    "m_numPositions",
    "m_numQuaternions",
    "m_positions",
    "m_velocities",
    "m_quaternions",
    "m_currentParameterValue",
    "m_parameterType",
    "m_referencePointXyz",
    "m_sunPosition",
    "m_sunVelocity",
    "m_gsd",
    "m_flyingHeight",
    "m_halfSwath",
    "m_halfTime",
    "m_covariance",
    "m_geoTransform",
    "m_projString",
};

//***************************************************************************
// UsgsAstroLineScannerSensorModel::replaceModelState
//***************************************************************************
void UsgsAstroProjectedSensorModel::replaceModelState(const std::string& stateString) {
  populateModel(variantMapFromJson(stateAsJson(stateString)));
}

void UsgsAstroProjectedSensorModel::populateModel(const VariantMap& state) {
  reset();
  LOG_INFO(
      
      "If you are using the projected model, please be aware that the "
      "sensor only supports projected images against ellipsoids. If "
      "you have projected using a more detailed shape model this sensor "
      "will return incorrect ground intersections.");

  m_subModelName = state.get<std::string>("m_subModelName");
  m_camera = getUsgsCsmModelFromVariantMap(state, m_subModelName, NULL);
  m_majorAxis = state.get<double>("m_majorAxis");
  m_minorAxis = state.get<double>("m_minorAxis");
  m_geoTransform = state.get<std::vector<double>>("m_geoTransform");
  m_projString = state.get<std::string>("m_projString");

  m_projCtx = proj_context_create();
  PJ_CONTEXT *C = m_projCtx;

#ifdef USGSCSM_EMBED_PROJ_DB
  // Serve proj.db from the copy embedded in the plugin, so no loose file or
  // PROJ_DATA is needed at runtime. The VFS ignores the path; it is nominal.
  // If it could not be registered, leave PROJ looking on disk for proj.db.
  if (const char *vfsName = usgscsm::ensureProjDbVfsRegistered()) {
    proj_context_set_sqlite3_vfs_name(C, vfsName);
    proj_context_set_database_path(C, "proj.db", nullptr, nullptr);
  } else {
    LOG_WARN("Could not register the in-memory proj.db VFS; falling back to "
             "PROJ's on-disk database lookup.");
  }
#endif

  m_isdProj = proj_create(C, (m_projString + " +type=crs").c_str());
  if (0 == m_isdProj) {
    LOG_INFO(
        
        "Failed to create isd transformation object");
    return;
  }

  std::string radius_a = "+a=" + std::to_string(m_majorAxis);
  std::string radius_b = "+b=" + std::to_string(m_minorAxis);
  std::string projString = "+proj=geocent " + radius_a + " " + radius_b + " +type=crs";
  m_ecefProj = proj_create(C, projString.c_str());
  if (0 == m_ecefProj) {
    LOG_INFO(
        
        "Failed to create geocent transformation object");
    return;
  }

  {
    ScopedCelestialBodyOverride ignoreCelestialBody;
    m_isdProj2ecefProj =
        proj_create_crs_to_crs_from_pj(C, m_isdProj, m_ecefProj, 0, 0);
  }

  LOG_INFO(
      
      "m_subModelName: {} "
      "m_majorAxis: {} "
      "m_minorAxis: {} "
      "m_geoTransform: {} {} {} {} {} {} "
      "m_projString: {} ",
      m_subModelName, m_majorAxis, m_minorAxis,
      m_geoTransform[0], m_geoTransform[1], m_geoTransform[2],
      m_geoTransform[3], m_geoTransform[4], m_geoTransform[5],
      m_projString);
}

//***************************************************************************
// UsgsAstroLineScannerSensorModel::getModelNameFromModelState
//***************************************************************************
std::string UsgsAstroProjectedSensorModel::getModelNameFromModelState(
    const std::string& model_state) {
  // Parse the string to JSON
  auto j = stateAsJson(model_state);
  // If model name cannot be determined, return a blank string
  std::string model_name;

  if (j.find("m_modelName") != j.end()) {
    model_name = j["m_modelName"];
  } else {
    csm::Error::ErrorType aErrorType = csm::Error::INVALID_SENSOR_MODEL_STATE;
    std::string aMessage = "No 'm_modelName' key in the model state object.";
    std::string aFunction = "UsgsAstroProjectedPlugin::getModelNameFromModelState";
    csm::Error csmErr(aErrorType, aMessage, aFunction);
    throw(csmErr);
  }
  if (model_name != _SENSOR_MODEL_NAME) {
    csm::Error::ErrorType aErrorType = csm::Error::SENSOR_MODEL_NOT_SUPPORTED;
    std::string aMessage = "Sensor model not supported.";
    std::string aFunction = "UsgsAstroProjectedPlugin::getModelNameFromModelState()";
    csm::Error csmErr(aErrorType, aMessage, aFunction);
    throw(csmErr);
  }
  return model_name;
}

VariantMap UsgsAstroProjectedSensorModel::getModelMap() const {
  auto state = getUsgsCsmModelMap(m_camera);
  std::string subModelName = state.get<std::string>("m_modelName");
  state.set<std::string>("m_subModelName", subModelName);
  state.set<std::string>("m_modelName", _SENSOR_MODEL_NAME);
  state.set<double>("m_majorAxis", m_majorAxis);
  state.set<double>("m_minorAxis", m_minorAxis);
  state.set<std::vector<double>>("m_geoTransform", m_geoTransform);
  state.set<std::string>("m_projString", m_projString);
  return state;
}

std::string UsgsAstroProjectedSensorModel::getModelJson() const {
  return jsonFromVariantMap(getModelMap()).dump(2);
}

std::string UsgsAstroProjectedSensorModel::getModelState() const {
  LOG_INFO(
      
      "m_subModelName: {} "
      "m_majorAxis: {} "
      "m_minorAxis: {} "
      "m_geoTransform: {}, {}, {}, {}, {}, {} "
      "m_projString: {} ",
      m_subModelName,
      m_majorAxis,
      m_minorAxis,
      m_geoTransform[0],
      m_geoTransform[1],
      m_geoTransform[2],
      m_geoTransform[3],
      m_geoTransform[4],
      m_geoTransform[5],
      m_projString);
  return getModelName() + "\n" + getModelJson();
}

//***************************************************************************
// UsgsAstroLineScannerSensorModel::reset
//***************************************************************************
void UsgsAstroProjectedSensorModel::reset() {
  LOG_DEBUG( "Running reset()");

  m_subModelName = "";
  m_majorAxis = 3400000.0;
  m_minorAxis = 3350000.0;
  m_geoTransform = std::vector<double>(6, 0.0);
  m_projString = "";
  if (m_camera) {
    delete m_camera;
  }
  if (m_isdProj) {
    proj_destroy(m_isdProj);
  }
  if (m_ecefProj) {
    proj_destroy(m_ecefProj);
  }
  if (m_isdProj2ecefProj) {
    proj_destroy(m_isdProj2ecefProj);
  }
  if (m_projCtx) {
    proj_context_destroy(m_projCtx);
  }
  m_camera = NULL;
  m_isdProj = NULL;
  m_ecefProj = NULL;
  m_isdProj2ecefProj = NULL;
  m_projCtx = NULL;
}

//*****************************************************************************
// UsgsAstroProjectedSensorModel Constructor
//*****************************************************************************
UsgsAstroProjectedSensorModel::UsgsAstroProjectedSensorModel() {}

//*****************************************************************************
// UsgsAstroProjectedSensorModel Destructor
//*****************************************************************************
UsgsAstroProjectedSensorModel::~UsgsAstroProjectedSensorModel() {
  if (m_camera) {
    delete m_camera;
  }
  if (m_isdProj) {
    proj_destroy(m_isdProj);
  }
  if (m_ecefProj) {
    proj_destroy(m_ecefProj);
  }
  if (m_isdProj2ecefProj) {
    proj_destroy(m_isdProj2ecefProj);
  }
  if (m_projCtx) {
    proj_context_destroy(m_projCtx);
  }
}

//---------------------------------------------------------------------------
// Core Photogrammetry
//---------------------------------------------------------------------------

//***************************************************************************
// UsgsAstroProjectedSensorModel::groundToImage
//***************************************************************************
csm::ImageCoord UsgsAstroProjectedSensorModel::groundToImage(
    const csm::EcefCoord &ground_pt, double desired_precision,
    double *achieved_precision, csm::WarningList *warnings) const {
  // Initialize all four fields, as PROJ reads them all
  PJ_COORD c_in = proj_coord(ground_pt.x, ground_pt.y, ground_pt.z, 0.0);
  LOG_INFO(
      
      "Ground point {}, {}, {}",
      c_in.xyz.x, c_in.xyz.y, c_in.xyz.z);
  PJ_COORD c_out = proj_trans(m_isdProj2ecefProj, PJ_INV, c_in);
  LOG_INFO(
      
      "Meters {}, {}",
      c_out.xyz.x, c_out.xyz.y);
  std::vector<double> lineSampleCoord = meterToPixel(c_out.xyz.x, c_out.xyz.y, m_geoTransform);
  csm::ImageCoord imagePt(lineSampleCoord[0], lineSampleCoord[1]);
  LOG_INFO(
      
      "groundToImage result of ({}, {})",
      imagePt.line, imagePt.samp);
  return imagePt;
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::groundToImage
//***************************************************************************
csm::ImageCoordCovar UsgsAstroProjectedSensorModel::groundToImage(
    const csm::EcefCoordCovar &groundPt, double desired_precision,
    double *achieved_precision, csm::WarningList *warnings) const {
  csm::ImageCoordCovar imageCoordCovar = m_camera->groundToImage(groundPt, desired_precision, achieved_precision, warnings);
  csm::ImageCoord projImagePt = groundToImage(groundPt);

  imageCoordCovar.line = projImagePt.line;
  imageCoordCovar.samp = projImagePt.samp;
  return imageCoordCovar;
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::imageToGround
//***************************************************************************
csm::EcefCoord UsgsAstroProjectedSensorModel::imageToGround(
    const csm::ImageCoord& image_pt, double height, double desired_precision,
    double* achieved_precision, csm::WarningList* warnings) const {
  LOG_INFO(
      
      "Computing imageToGround for {}, {}, {}, with desired precision {}",
      image_pt.line, image_pt.samp, height, desired_precision);

  double x = 0, y = 0, z = 0;
  double meterLine, meterSamp;
  std::vector<double> meterCoord = pixelToMeter(image_pt.line, image_pt.samp, m_geoTransform);
  meterLine = meterCoord[0];
  meterSamp = meterCoord[1];
  LOG_INFO(
      
      "METERS X: {0:.15f}", meterLine);
  LOG_INFO(
      
      "METERS Y: {0:.15f}", meterSamp);
  // The third field is the height above the ellipsoid. All four must be set.
  PJ_COORD c_in = proj_coord(meterSamp, meterLine, height, 0.0);
  PJ_COORD c_out = proj_trans(m_isdProj2ecefProj, PJ_FWD, c_in);
  x = c_out.xyz.x, y = c_out.xyz.y, z = c_out.xyz.z;
  LOG_INFO(
      
      "imageToGround result {} {} {}",
      x, y, z);
  return csm::EcefCoord(x, y, z);
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::imageToGround
//***************************************************************************
csm::EcefCoordCovar UsgsAstroProjectedSensorModel::imageToGround(
    const csm::ImageCoordCovar& image_pt, double height, double heightVariance,
    double desired_precision, double* achieved_precision,
    csm::WarningList* warnings) const {
  csm::EcefCoord groundCoord = imageToGround(image_pt, height);
  csm::ImageCoord cameraImagePt = m_camera->groundToImage(groundCoord);
  csm::ImageCoordCovar cameraImagePtCovar(cameraImagePt.line, cameraImagePt.samp);
  
  return m_camera->imageToGround(cameraImagePtCovar, height, heightVariance, desired_precision, achieved_precision, warnings);
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::imageToProximateImagingLocus
//***************************************************************************
csm::EcefLocus UsgsAstroProjectedSensorModel::imageToProximateImagingLocus(
    const csm::ImageCoord& image_pt, const csm::EcefCoord& ground_pt,
    double desired_precision, double* achieved_precision,
    csm::WarningList* warnings) const {
  csm::EcefCoord projGround = imageToGround(image_pt, 0);
  csm::ImageCoord cameraImagePt = m_camera->groundToImage(projGround);

  return m_camera->imageToProximateImagingLocus(cameraImagePt, ground_pt, desired_precision, achieved_precision, warnings);
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::imageToRemoteImagingLocus
//***************************************************************************
csm::EcefLocus UsgsAstroProjectedSensorModel::imageToRemoteImagingLocus(
    const csm::ImageCoord& image_pt, double desired_precision,
    double* achieved_precision, csm::WarningList* warnings) const {
  // Go from proj x, y to latlon then ground to image
  // Convert imagept to camera imagept
  csm::EcefCoord groundCoord = imageToGround(image_pt, 0);
  csm::ImageCoord cameraImagePt = m_camera->groundToImage(groundCoord);

  return m_camera->imageToRemoteImagingLocus(cameraImagePt, desired_precision, achieved_precision, warnings);
}

//---------------------------------------------------------------------------
// Uncertainty Propagation
//---------------------------------------------------------------------------

//***************************************************************************
// UsgsAstroProjectedSensorModel::computeGroundPartials
//***************************************************************************
std::vector<double> UsgsAstroProjectedSensorModel::computeGroundPartials(
    const csm::EcefCoord& ground_pt) const {
  return m_camera->computeGroundPartials(ground_pt);
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::computeSensorPartials
//***************************************************************************
csm::RasterGM::SensorPartials UsgsAstroProjectedSensorModel::computeSensorPartials(
    int index, const csm::EcefCoord &groundPt, double desiredPrecision,
    double *achievedPrecision, csm::WarningList *warnings) const {
  LOG_INFO(
      "Calculating computeSensorPartials for ground point {}, {}, {} with "
      "desired precision {}",
      groundPt.x, groundPt.y, groundPt.z, desiredPrecision);

  csm::ImageCoord imagePt = m_camera->groundToImage(groundPt, desiredPrecision, achievedPrecision);

  return m_camera->computeSensorPartials(index, imagePt, groundPt, desiredPrecision,
                                         achievedPrecision, warnings);
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::computeSensorPartials
//***************************************************************************
csm::RasterGM::SensorPartials UsgsAstroProjectedSensorModel::computeSensorPartials(
    int index, const csm::ImageCoord &imagePt, const csm::EcefCoord &groundPt,
    double desiredPrecision, double *achievedPrecision,
    csm::WarningList *warnings) const {
  return m_camera->computeSensorPartials(index, imagePt, groundPt, desiredPrecision,
                                         achievedPrecision, warnings);
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::computeAllSensorPartials
//***************************************************************************
std::vector<csm::RasterGM::SensorPartials>
UsgsAstroProjectedSensorModel::computeAllSensorPartials(
    const csm::EcefCoord& ground_pt, csm::param::Set pSet,
    double desired_precision, double* achieved_precision,
    csm::WarningList* warnings) const {

  LOG_INFO(
      "Computing computeAllSensorPartials for ground point {}, {}, {} with "
      "desired precision {}",
      ground_pt.x, ground_pt.y, ground_pt.z, desired_precision);
  csm::ImageCoord image_pt =
      m_camera->groundToImage(ground_pt, desired_precision, achieved_precision, warnings);

  return computeAllSensorPartials(image_pt, ground_pt, pSet, desired_precision,
                                  achieved_precision, warnings);
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::computeAllSensorPartials
//***************************************************************************
std::vector<csm::RasterGM::SensorPartials>
UsgsAstroProjectedSensorModel::computeAllSensorPartials(
    const csm::ImageCoord& image_pt, const csm::EcefCoord& ground_pt,
    csm::param::Set pSet, double desired_precision, double* achieved_precision,
    csm::WarningList* warnings) const {

  return m_camera->computeAllSensorPartials(image_pt, ground_pt, pSet, desired_precision,
                                            achieved_precision, warnings);
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::getParameterCovariance
//***************************************************************************
double UsgsAstroProjectedSensorModel::getParameterCovariance(int index1,
                                                      int index2) const {
  return m_camera->getParameterCovariance(index1, index2);
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::setParameterCovariance
//***************************************************************************
void UsgsAstroProjectedSensorModel::setParameterCovariance(int index1, int index2,
                                                    double covariance) {
  m_camera->setParameterCovariance(index1, index2, covariance);
}

//---------------------------------------------------------------------------
// Time and Trajectory
//---------------------------------------------------------------------------

//***************************************************************************
// UsgsAstroProjectedSensorModel::getTrajectoryIdentifier
//***************************************************************************
std::string UsgsAstroProjectedSensorModel::getTrajectoryIdentifier() const {
  return m_camera->getTrajectoryIdentifier();
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::getReferenceDateAndTime
//***************************************************************************
std::string UsgsAstroProjectedSensorModel::getReferenceDateAndTime() const {
  return m_camera->getReferenceDateAndTime();
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::getImageTime
//***************************************************************************
double UsgsAstroProjectedSensorModel::getImageTime(
    const csm::ImageCoord& image_pt) const {
  return m_camera->getImageTime(image_pt);
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::getSensorPosition
//***************************************************************************
csm::EcefCoord UsgsAstroProjectedSensorModel::getSensorPosition(
    const csm::ImageCoord& imagePt) const {
  csm::EcefCoord ground = imageToGround(imagePt, 0);
  csm::ImageCoord cameraImagePt = m_camera->groundToImage(ground);

  return getSensorPosition(m_camera->getImageTime(cameraImagePt));
}

//***************************************************************************
// UsgsAstroLsSensorModel::getSensorPosition
//***************************************************************************
csm::EcefCoord UsgsAstroProjectedSensorModel::getSensorPosition(double time) const {
  return m_camera->getSensorPosition(time);
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::getSensorVelocity
//***************************************************************************
csm::EcefVector UsgsAstroProjectedSensorModel::getSensorVelocity(
    const csm::ImageCoord& imagePt) const {
  csm::EcefCoord ground = imageToGround(imagePt, 0);
  csm::ImageCoord cameraImagePt = m_camera->groundToImage(ground);

  return getSensorVelocity(m_camera->getImageTime(cameraImagePt));
}

//***************************************************************************
// UsgsAstroLsSensorModel::getSensorPosition
//***************************************************************************
csm::EcefVector UsgsAstroProjectedSensorModel::getSensorVelocity(double time) const {
  return m_camera->getSensorVelocity(time);
}

//---------------------------------------------------------------------------
// Sensor Model Parameters
//---------------------------------------------------------------------------

//***************************************************************************
// UsgsAstroProjectedSensorModel::setParameterValue
//***************************************************************************
void UsgsAstroProjectedSensorModel::setParameterValue(int index, double value) {
  m_camera->setParameterValue(index, value);
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::getParameterValue
//***************************************************************************
double UsgsAstroProjectedSensorModel::getParameterValue(int index) const {
  return m_camera->getParameterValue(index);
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::getParameterName
//***************************************************************************
std::string UsgsAstroProjectedSensorModel::getParameterName(int index) const {
  return m_camera->getParameterName(index);
}

std::string UsgsAstroProjectedSensorModel::getParameterUnits(int index) const {
  // All parameters are meters or scaled to meters
  return m_camera->getParameterUnits(index);
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::getNumParameters
//***************************************************************************
int UsgsAstroProjectedSensorModel::getNumParameters() const {
  return m_camera->getNumParameters();
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::getParameterType
//***************************************************************************
csm::param::Type UsgsAstroProjectedSensorModel::getParameterType(int index) const {
  return m_camera->getParameterType(index);
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::setParameterType
//***************************************************************************
void UsgsAstroProjectedSensorModel::setParameterType(int index,
                                              csm::param::Type pType) {
  m_camera->setParameterType(index, pType);
}

//---------------------------------------------------------------------------
// Sensor Model Information
//---------------------------------------------------------------------------

//***************************************************************************
// UsgsAstroProjectedSensorModel::getPedigree
//***************************************************************************
std::string UsgsAstroProjectedSensorModel::getPedigree() const {
  return "USGS_PROJECTED";
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::getImageIdentifier
//***************************************************************************
std::string UsgsAstroProjectedSensorModel::getImageIdentifier() const {
  return m_camera->getImageIdentifier();
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::setImageIdentifier
//***************************************************************************
void UsgsAstroProjectedSensorModel::setImageIdentifier(const std::string& imageId,
                                                csm::WarningList* warnings) {
  m_camera->setImageIdentifier(imageId, warnings);
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::getSensorIdentifier
//***************************************************************************
std::string UsgsAstroProjectedSensorModel::getSensorIdentifier() const {
  return m_camera->getSensorIdentifier();
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::getPlatformIdentifier
//***************************************************************************
std::string UsgsAstroProjectedSensorModel::getPlatformIdentifier() const {
  return m_camera->getPlatformIdentifier();
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::setReferencePoint
//***************************************************************************
void UsgsAstroProjectedSensorModel::setReferencePoint(
    const csm::EcefCoord& ground_pt) {
  m_camera->setReferencePoint(ground_pt);
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::getReferencePoint
//***************************************************************************
csm::EcefCoord UsgsAstroProjectedSensorModel::getReferencePoint() const {
  // Return ground point at image center
  return m_camera->getReferencePoint();
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::getSensorModelName
//***************************************************************************
std::string UsgsAstroProjectedSensorModel::getModelName() const {
  return UsgsAstroProjectedSensorModel::_SENSOR_MODEL_NAME;
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::getImageStart
//***************************************************************************
csm::ImageCoord UsgsAstroProjectedSensorModel::getImageStart() const {
  return m_camera->getImageStart();
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::getImageSize
//***************************************************************************
csm::ImageVector UsgsAstroProjectedSensorModel::getImageSize() const {
  return m_camera->getImageSize();
}

//---------------------------------------------------------------------------
//  Monoscopic Mensuration
//---------------------------------------------------------------------------

//***************************************************************************
// UsgsAstroProjectedSensorModel::getValidHeightRange
//***************************************************************************
std::pair<double, double> UsgsAstroProjectedSensorModel::getValidHeightRange() const {
  return m_camera->getValidHeightRange();
}


//***************************************************************************
// UsgsAstroProjectedSensorModel::getValidImageRange
//***************************************************************************
std::pair<csm::ImageCoord, csm::ImageCoord>
UsgsAstroProjectedSensorModel::getValidImageRange() const {
  return m_camera->getValidImageRange();
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::getIlluminationDirection
//***************************************************************************
csm::EcefVector UsgsAstroProjectedSensorModel::getIlluminationDirection(
    const csm::EcefCoord& groundPt) const {
  return m_camera->getIlluminationDirection(groundPt);
}

//---------------------------------------------------------------------------
//  Error Correction
//---------------------------------------------------------------------------

//***************************************************************************
// UsgsAstroProjectedSensorModel::getNumGeometricCorrectionSwitches
//***************************************************************************
int UsgsAstroProjectedSensorModel::getNumGeometricCorrectionSwitches() const {
  return m_camera->getNumGeometricCorrectionSwitches();
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::getGeometricCorrectionName
//***************************************************************************
std::string UsgsAstroProjectedSensorModel::getGeometricCorrectionName(
    int index) const {
  return m_camera->getGeometricCorrectionName(index);
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::setGeometricCorrectionSwitch
//***************************************************************************
void UsgsAstroProjectedSensorModel::setGeometricCorrectionSwitch(
    int index, bool value, csm::param::Type pType) {
  m_camera->setGeometricCorrectionSwitch(index, value, pType);
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::getGeometricCorrectionSwitch
//***************************************************************************
bool UsgsAstroProjectedSensorModel::getGeometricCorrectionSwitch(int index) const {
  return m_camera->getGeometricCorrectionSwitch(index);
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::getCrossCovarianceMatrix
//***************************************************************************
std::vector<double> UsgsAstroProjectedSensorModel::getCrossCovarianceMatrix(
    const csm::GeometricModel& comparisonModel, csm::param::Set pSet,
    const csm::GeometricModel::GeometricModelList& otherModels) const {
  return m_camera->getCrossCovarianceMatrix(comparisonModel, pSet, otherModels);
}

//***************************************************************************
// UsgsAstroLineScannerSensorModel::getCorrelationModel
//***************************************************************************
const csm::CorrelationModel& UsgsAstroProjectedSensorModel::getCorrelationModel()
    const {
  return m_camera->getCorrelationModel();
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::getUnmodeledCrossCovariance
//***************************************************************************
std::vector<double> UsgsAstroProjectedSensorModel::getUnmodeledCrossCovariance(
    const csm::ImageCoord& pt1, const csm::ImageCoord& pt2) const {
  return m_camera->getUnmodeledCrossCovariance(pt1, pt2);
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::getCollectionIdentifier
//***************************************************************************
std::string UsgsAstroProjectedSensorModel::getCollectionIdentifier() const {
  return m_camera->getCollectionIdentifier();
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::hasShareableParameters
//***************************************************************************
bool UsgsAstroProjectedSensorModel::hasShareableParameters() const {
  return m_camera->hasShareableParameters();
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::isParameterShareable
//***************************************************************************
bool UsgsAstroProjectedSensorModel::isParameterShareable(int index) const {
  // Parameter sharing is not supported for this sensor
  return m_camera->isParameterShareable(index);
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::getParameterSharingCriteria
//***************************************************************************
csm::SharingCriteria UsgsAstroProjectedSensorModel::getParameterSharingCriteria(
    int index) const {
  return m_camera->getParameterSharingCriteria(index);
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::getSensorType
//***************************************************************************
std::string UsgsAstroProjectedSensorModel::getSensorType() const {
  return m_camera->getSensorType();
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::getSensorMode
//***************************************************************************
std::string UsgsAstroProjectedSensorModel::getSensorMode() const {
  return m_camera->getSensorMode();
}

//***************************************************************************
// UsgsAstroProjectedSensorModel::getVersion
//***************************************************************************
csm::Version UsgsAstroProjectedSensorModel::getVersion() const {
  return csm::Version(1, 0, 0);
}

//***************************************************************************
// UsgsAstroLineScannerSensorModel::getEllipsoid
//***************************************************************************
csm::Ellipsoid UsgsAstroProjectedSensorModel::getEllipsoid() const {
  return csm::Ellipsoid(m_majorAxis, m_minorAxis);
}

void UsgsAstroProjectedSensorModel::setEllipsoid(const csm::Ellipsoid& ellipsoid) {
  m_majorAxis = ellipsoid.getSemiMajorRadius();
  m_minorAxis = ellipsoid.getSemiMinorRadius();
  // Needs to set cameras ellipsoid but RasterGM is not a SettableEllipsoid
}

//***************************************************************************
// UsgsAstroLineScannerSensorModel::constructStateFromIsd
//***************************************************************************
VariantMap UsgsAstroProjectedSensorModel::constructStateFromIsd(
    const std::string imageSupportData, const std::string modelName,
    csm::WarningList *warnings)
{
  json state = json::parse(imageSupportData);

  // Clean up existing camera if present to prevent memory leak
  if (m_camera) {
    delete m_camera;
    m_camera = nullptr;
  }
  m_camera = getUsgsCsmModelFromIsd(imageSupportData, modelName, warnings);
  VariantMap projState = getUsgsCsmModelMap(m_camera);

  // Force update the modelName
  projState.set<std::string>("m_modelName", m_camera->getModelName());
  projState.set<std::string>("m_subModelName", m_camera->getModelName());
  projState.set<std::vector<double>>("m_geoTransform", ale::getGeoTransform(state));
  projState.set<std::string>("m_projString", ale::getProjection(state));
  LOG_INFO(
      
      "m_modelName: {} "
      "m_subModelName: {} "
      "m_geoTransform size: {} "
      "m_projString: {} ",
      projState.get<std::string>("m_modelName"),
      projState.get<std::string>("m_subModelName"),
      projState.get<std::vector<double>>("m_geoTransform").size(),
      projState.get<std::string>("m_projString"));
  // The state data will still be updated when a sensor model is created since
  // some state data is not in the ISD and requires a SM to compute them.
  return projState;
}