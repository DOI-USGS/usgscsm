#include "Distortion.h"
#include "Utilities.h"

#include <csm/Error.h>
#include <string>

// TGO CaSSIS rational distortion helper. The model (Tulyakov/Ivanov, EPFL) is a
// ratio of quadratics with basis chi = [x^2, x*y, y^2, x, y, 1]. Each direction
// uses three 6-vectors A1, A2, A3, so x_out = (A1.chi)/(A3.chi), y_out =
// (A2.chi)/(A3.chi). Ported from ISIS TgoCassisDistortionMap. A points at the
// first of 6 contiguous coefficients.
static double cassisChiDotA(double x, double y, const double *A) {
  return A[0] * x * x + A[1] * x * y + A[2] * y * y + A[3] * x + A[4] * y + A[5];
}

// CaSSIS CCD is 2048 px at a 0.01 mm pitch. The rational model is only valid on
// the CCD; outside the box (and where the A3 denominator has roots) ISIS returns
// the input unchanged. Match that guard here. Bound = 0.5*pitch*width + 0.2 mm.
static const double cassisFocalBound = 0.5 * 0.01 * 2048.0 + 0.2;

// Compute Legendre polynomial P_n(x) for n = 0 to 5.
// Using recurrence relation: (n+1)P_{n+1}(x) = (2n+1)xP_n(x) - nP_{n-1}(x)
// with P_0(x) = 1 and P_1(x) = x.
static void computeLegendrePolynomials(double x, double *P) {
  P[0] = 1.0;
  P[1] = x;
  P[2] = (3.0 * x * x - 1.0) / 2.0;
  P[3] = (5.0 * x * x * x - 3.0 * x) / 2.0;
  P[4] = (35.0 * x * x * x * x - 30.0 * x * x + 3.0) / 8.0;
  P[5] = (63.0 * x * x * x * x * x - 70.0 * x * x * x + 15.0 * x) / 8.0;
}

// Compute Legendre distortion corrections given scaled coordinates [-1, 1]
// and 20 coefficients for each direction. Coefficients are ordered as cross-products:
// P_0(x)*P_1(y), P_1(x)*P_0(y), P_0(x)*P_2(y), P_1(x)*P_1(y), P_2(x)*P_0(y), ...
// Ported from ISIS NewHorizonsMvicFrameCameraDistortionMap.
static void computeLegendreDistortionCorrections(double xscaled, double yscaled,
                                                 const std::vector<double> &xCoeffs,
                                                 const std::vector<double> &yCoeffs,
                                                 double &deltax, double &deltay) {
  if (xCoeffs.size() != 20 || yCoeffs.size() != 20) {
    // If we don't have exactly 20 coefficients, return zero correction
    deltax = 0.0;
    deltay = 0.0;
    return;
  }

  double lpx[6], lpy[6];
  computeLegendrePolynomials(xscaled, lpx);
  computeLegendrePolynomials(yscaled, lpy);

  deltax =
      xCoeffs[0] * lpx[0] * lpy[1] +
      xCoeffs[1] * lpx[1] * lpy[0] +
      xCoeffs[2] * lpx[0] * lpy[2] +
      xCoeffs[3] * lpx[1] * lpy[1] +
      xCoeffs[4] * lpx[2] * lpy[0] +
      xCoeffs[5] * lpx[0] * lpy[3] +
      xCoeffs[6] * lpx[1] * lpy[2] +
      xCoeffs[7] * lpx[2] * lpy[1] +
      xCoeffs[8] * lpx[3] * lpy[0] +
      xCoeffs[9] * lpx[0] * lpy[4] +
      xCoeffs[10] * lpx[1] * lpy[3] +
      xCoeffs[11] * lpx[2] * lpy[2] +
      xCoeffs[12] * lpx[3] * lpy[1] +
      xCoeffs[13] * lpx[4] * lpy[0] +
      xCoeffs[14] * lpx[0] * lpy[5] +
      xCoeffs[15] * lpx[1] * lpy[4] +
      xCoeffs[16] * lpx[2] * lpy[3] +
      xCoeffs[17] * lpx[3] * lpy[2] +
      xCoeffs[18] * lpx[4] * lpy[1] +
      xCoeffs[19] * lpx[5] * lpy[0];

  deltay =
      yCoeffs[0] * lpx[0] * lpy[1] +
      yCoeffs[1] * lpx[1] * lpy[0] +
      yCoeffs[2] * lpx[0] * lpy[2] +
      yCoeffs[3] * lpx[1] * lpy[1] +
      yCoeffs[4] * lpx[2] * lpy[0] +
      yCoeffs[5] * lpx[0] * lpy[3] +
      yCoeffs[6] * lpx[1] * lpy[2] +
      yCoeffs[7] * lpx[2] * lpy[1] +
      yCoeffs[8] * lpx[3] * lpy[0] +
      yCoeffs[9] * lpx[0] * lpy[4] +
      yCoeffs[10] * lpx[1] * lpy[3] +
      yCoeffs[11] * lpx[2] * lpy[2] +
      yCoeffs[12] * lpx[3] * lpy[1] +
      yCoeffs[13] * lpx[4] * lpy[0] +
      yCoeffs[14] * lpx[0] * lpy[5] +
      yCoeffs[15] * lpx[1] * lpy[4] +
      yCoeffs[16] * lpx[2] * lpy[3] +
      yCoeffs[17] * lpx[3] * lpy[2] +
      yCoeffs[18] * lpx[4] * lpy[1] +
      yCoeffs[19] * lpx[5] * lpy[0];
}

/**
 * @description Calculates the Jacobian matrix of the distortion function at a specific point (x, y). 
 * The distortion model is based on the given optical distortion coefficients.
 *
 * @param x The x-coordinate of the point for which the Jacobian of the distortion is to be computed.
 * @param y The y-coordinate of the point for which the Jacobian of the distortion is to be computed.
 * @param jacobian A pointer to an array where the resulting Jacobian matrix will be stored. This 
 * matrix is represented as an array of doubles corresponding to the 2x2 Jacobian matrix flattened: 
 * [dxdx, dxdy, dydx, dydy].
 * @param opticalDistCoeffs A vector of optical distortion coefficients.
 * 
 * @returns distortedJacobian The function does not return a value but instead fills the provided 'jacobian' 
 * array with the distorted Jacobian matrix elements.
 */
void transverseDistortionJacobian(double x, double y, double *jacobian,
                                  std::vector<double> const& opticalDistCoeffs) {
  double d_dx[10];
  d_dx[0] = 0;
  d_dx[1] = 1;
  d_dx[2] = 0;
  d_dx[3] = 2 * x;
  d_dx[4] = y;
  d_dx[5] = 0;
  d_dx[6] = 3 * x * x;
  d_dx[7] = 2 * x * y;
  d_dx[8] = y * y;
  d_dx[9] = 0;
  double d_dy[10];
  d_dy[0] = 0;
  d_dy[1] = 0;
  d_dy[2] = 1;
  d_dy[3] = 0;
  d_dy[4] = x;
  d_dy[5] = 2 * y;
  d_dy[6] = 0;
  d_dy[7] = x * x;
  d_dy[8] = 2 * x * y;
  d_dy[9] = 3 * y * y;

  jacobian[0] = 0;  // xx
  jacobian[1] = 0;  // xy
  jacobian[2] = 0;  // yx
  jacobian[3] = 0;  // yy

  int xPointer = 0;
  int yPointer = opticalDistCoeffs.size() / 2;

  for (int i = 0; i < 10; xPointer++, yPointer++, i++) {
    jacobian[0] = jacobian[0] + d_dx[i] * opticalDistCoeffs[xPointer];
    jacobian[1] = jacobian[1] + d_dy[i] * opticalDistCoeffs[xPointer];
    jacobian[2] = jacobian[2] + d_dx[i] * opticalDistCoeffs[yPointer];
    jacobian[3] = jacobian[3] + d_dy[i] * opticalDistCoeffs[yPointer];
  }
}

/**
 * @description Compute distorted focal plane (dx,dy) coordinate  given an
 * undistorted focal plane (ux,uy) coordinate. This uses the third order Taylor
 * approximation to the distortion model.
 *
 * @param ux Undistorted x
 * @param uy Undistorted y
 * @param opticalDistCoeffs For both X and Y coefficients
 *
 * @returns distortedPoint Newly adjusted focal plane coordinates as an x, y
 * tuple
 */
void computeTransverseDistortion(double ux, double uy, double &dx, double &dy,
                                 std::vector<double> const& opticalDistCoeffs) {
  double f[10];
  f[0] = 1;
  f[1] = ux;
  f[2] = uy;
  f[3] = ux * ux;
  f[4] = ux * uy;
  f[5] = uy * uy;
  f[6] = ux * ux * ux;
  f[7] = ux * ux * uy;
  f[8] = ux * uy * uy;
  f[9] = uy * uy * uy;

  int xPointer = 0;
  int yPointer = opticalDistCoeffs.size() / 2;

  dx = 0.0;
  dy = 0.0;

  for (int i = 0; i < 10; xPointer++, yPointer++, i++) {
    dx = dx + f[i] * opticalDistCoeffs[xPointer];
    dy = dy + f[i] * opticalDistCoeffs[yPointer];
  }
}


/**
 * @description Computes the distorted focal plane coordinates (dx, dy) from undistorted coordinates 
 * (ux, uy) using the radial-tangential distortion model. This model uses 5 coefficients: 3 for
 * radial distortion (k1, k2, k3) and 2 for tangential distortion (p1, p2). The function is designed
 * to align with the results of the OpenCV's cv::projectPoints() function when used with zero rotation,
 * zero translation, and an identity camera matrix. The distortion coefficients are expected in the
 * order [k1, k2, p1, p2, k3] within opticalDistCoeffs.
 * 
 * @param ux The x-coordinate of the undistorted point.
 * @param uy The y-coordinate of the undistorted point.
 * @param dx Reference to a double where the x-coordinate of the distorted point will be stored.
 * @param dy Reference to a double where the y-coordinate of the distorted point will be stored.
 * @param opticalDistCoeffs Constant reference to a vector containing the distortion coefficients.
 * 
 * @throws csm::Error If opticalDistCoeffs does not contain exactly 5 elements.
 */
void computeRadTanDistortion(double ux, double uy, double &dx, double &dy,
                             std::vector<double> const& opticalDistCoeffs) {

  if (opticalDistCoeffs.size() != 5) {
    csm::Error::ErrorType errorType = csm::Error::INDEX_OUT_OF_RANGE;
    std::string message =
        "Distortion coefficients for the radtan distortion model must be of size 5, "
        "in the order k1, k2, p1, p2, k3. Got: " + std::to_string(opticalDistCoeffs.size());
    std::string function = "computeRadTanDistortion";
    throw csm::Error(errorType, message, function);
  }
  
  // Shorten notation
  double x = ux, y = uy; 
  double k1 = opticalDistCoeffs[0];
  double k2 = opticalDistCoeffs[1];
  double p1 = opticalDistCoeffs[2];
  double p2 = opticalDistCoeffs[3];
  double k3 = opticalDistCoeffs[4];
  
  double r2 = (x * x) + (y * y);
  
  dx = x * (1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2)
     + (2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x));
       
  dy = y * (1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2)
     + (p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y);
}

/**
 * @description Computes the Jacobian matrix of the radial-tangential distortion model at a 
 * given point (x, y). This function provides partial derivatives of the distorted 
 * coordinates with respect to the undistorted coordinates, facilitating calibration and 
 * error estimation tasks. It assumes a distortion model characterized by five coefficients:
 * (k1, k2, p1, p2, k3) stored in opticalDistCoeffs in the specified order. The computed 
 * Jacobian is stored in the provided 'jacobian' array, organized as:
 * [dfx/dx, dfx/dy, dfy/dx, dfy/dy].
 * 
 * @param x The x-coordinate of the point.
 * @param y The y-coordinate of the point.
 * @param jacobian Pointer to an array where the resulting 2x2 Jacobian matrix will be stored.
 * @param opticalDistCoeffs Constant reference to a vector containing the optical distortion 
 * coefficients.
 */
void radTanDistortionJacobian(double x, double y, double *jacobian,
                              std::vector<double> const& opticalDistCoeffs) {

  double k1 = opticalDistCoeffs[0];
  double k2 = opticalDistCoeffs[1];
  double p1 = opticalDistCoeffs[2];
  double p2 = opticalDistCoeffs[3];
  double k3 = opticalDistCoeffs[4];
  
  double r2 = x * x + y * y;
  double dr2dx = 2.0 * x;
  double dr2dy = 2.0 * y;

  // dfx / dx 
  jacobian[0] = (1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2)    
              + x * (k1 * dr2dx + k2 * dr2dx * 2.0 * r2 + k3 * dr2dx * 3.0 * r2 * r2)
              + 2.0 * p1 * y + p2 * (dr2dx + 4.0 * x);
  
  // dfx / dy
  jacobian[1] = x * (k1 * dr2dy + k2 * dr2dy * 2.0 * r2 + k3 * dr2dy * 3.0 * r2 * r2)
              + 2.0 * p1 * x  + p2 * dr2dy;
              
  // dfy / dx
  jacobian[2] = y * (k1 * dr2dx + k2 * dr2dx * 2.0 * r2 + k3 * dr2dx * 3.0 * r2 * r2)
              + (p1 * dr2dx + 2.0 * p2 * y);
  
  // dfy / dy
  jacobian[3] = (1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2)
              + y * (k1 * dr2dy + k2 * dr2dy * 2.0 * r2 + k3 * dr2dy * 3.0 * r2 * r2)
              + p1 * (dr2dy + 4.0 * y) + 2.0 * p2 * x;
}

/**
 * @description Removes distortion based on Line Scanner/Camera Sensor Model in use
 *
 * @param dx Distorted x
 * @param dy Distorted y
 * @param ux Undistorted x
 * @param uy Undistorted y
 * @param opticalDistCoeffs For both X and Y coefficients
 * @param distortionType The type of distortion being removed, based on the distortion 
 * model used
 * @param tolerance Accepted tolerance to permit in calculations, set as 1.0E-6 by 
 * default
 * 
 * @returns undistortedPoint Re-adjusted focal plane coordinates as an x, y tuple
 */
void removeDistortion(double dx, double dy, double &ux, double &uy,
                      std::vector<double> const& opticalDistCoeffs,
                      double focalLength,
                      DistortionType distortionType, const double tolerance) {
  ux = dx;
  uy = dy;

  switch (distortionType) {
    // Compute undistorted focal plane coordinate given a distorted
    // coordinate set and the distortion coefficients
    case RADIAL: {
      double rr = dx * dx + dy * dy;

      double dr = opticalDistCoeffs[0] +
                  (rr * (opticalDistCoeffs[1] + rr * opticalDistCoeffs[2]));

      ux = dx * (1.0 - dr);
      uy = dy * (1.0 - dr);
    } break;

    // Computes undistorted focal plane (x,y) coordinates given a distorted
    // focal plane (x,y) coordinate. The undistorted coordinates are solved for
    // using the Newton-Raphson method for root-finding if the
    // distortionFunction method is invoked.
    case TRANSVERSE: {
      // Solve the distortion equation using the Newton-Raphson method.
      // Set the error tolerance to about one millionth of a NAC pixel.
      // The maximum number of iterations of the Newton-Raphson method.
      newtonRaphson(dx, dy, ux, uy, opticalDistCoeffs, distortionType, tolerance, 
                    computeTransverseDistortion, transverseDistortionJacobian);
    } break;

    case KAGUYALISM: {
      // Apply distortion correction
      // see: SEL_TC_V01.TI and SEL_MI_V01.TI
      // r2 = x^2 + y^2
      //   Line-of-sight vector of pixel no. n can be expressed as below.

      //  Distortion coefficients information:
      //   INS<INSTID>_DISTORTION_COEF_X  = ( a0, a1, a2, a3)
      //   INS<INSTID>_DISTORTION_COEF_Y  = ( b0, b1, b2, b3),
      //
      // Distance r from the center:
      //   r = - (n - INS<INSTID>_CENTER) * INS<INSTID>_PIXEL_SIZE.

      // Line-of-sight vector v is calculated as
      //   v[X] = INS<INSTID>BORESIGHT[X]
      //          +a0 +a1*r +a2*r^2 +a3*r^3 ,
      //   v[Y] = INS<INSTID>BORESIGHT[Y]
      //           b0 +b1*r +b2*r^2 +b3*r^3
      //   v[Z] = INS<INSTID>BORESIGHT[Z] .

      // Coeffs should be [boresightX,x0,x1,x2,x3,boresightY,y0,y1,y2,y3]
      if (opticalDistCoeffs.size() != 10) {
        csm::Error::ErrorType errorType = csm::Error::INDEX_OUT_OF_RANGE;
        std::string message =
            "Distortion coefficients for Kaguya LISM must be of size 10, "
            "got: " +
            std::to_string(opticalDistCoeffs.size());
        std::string function = "removeDistortion";
        throw csm::Error(errorType, message, function);
      }

      double boresightX = opticalDistCoeffs[0];
      std::vector<double> odkx(opticalDistCoeffs.begin() + 1,
                               opticalDistCoeffs.begin() + 5);
      double boresightY = opticalDistCoeffs[5];
      std::vector<double> odky(opticalDistCoeffs.begin() + 6,
                               opticalDistCoeffs.begin() + 10);

      double r2 = dx * dx + dy * dy;
      double r = sqrt(r2);
      double r3 = r2 * r;

      double dr_x = odkx[0] + odkx[1] * r + odkx[2] * r2 + odkx[3] * r3;
      double dr_y = odky[0] + odky[1] * r + odky[2] * r2 + odky[3] * r3;

      ux += dr_x + boresightX;
      uy += dr_y + boresightY;
    } break;

    // The dawn distortion model is "reversed" from other distortion models so
    // the remove function iteratively computes undistorted coordinates based on
    // the distorted coordinates, rather than iteratively computing distorted
    // coordinates to undistorted coordinates.
    case DAWNFC: {
      double r2;
      int numAttempts = 1;
      bool done;

      /****************************************************************************
       * Pre-loop initializations
       ****************************************************************************/

      r2 = dy * dy + dx * dx;
      double guess_dx, guess_dy;
      double guess_ux, guess_uy;

      /****************************************************************************
       * Loop ...
       ****************************************************************************/
      do {
        guess_ux = dx / (1.0 + opticalDistCoeffs[0] * r2);
        guess_uy = dy / (1.0 + opticalDistCoeffs[0] * r2);

        r2 = guess_uy * guess_uy + guess_ux * guess_ux;

        guess_dx = guess_ux * (1.0 + opticalDistCoeffs[0] * r2);
        guess_dy = guess_uy * (1.0 + opticalDistCoeffs[0] * r2);

        done = false;

        if (abs(guess_dx - dx) < tolerance && abs(guess_dy - dy) < tolerance) {
          done = true;
        }

        /* Not converging so bomb */
        numAttempts++;
        if (numAttempts > 20) {
          std::cout << "Didn't converge" << std::endl;
          return;
        }
      } while (!done);

      /****************************************************************************
       * Success ...
       ****************************************************************************/

      ux = guess_ux;
      uy = guess_uy;
    } break;

    // LROLROCNAC
    case LROLROCNAC: {
      if (opticalDistCoeffs.size() != 1) {
        csm::Error::ErrorType errorType = csm::Error::INDEX_OUT_OF_RANGE;
        std::string message =
            "Distortion coefficients for LRO LROC NAC must be of size 1, "
            "current size: " +
            std::to_string(opticalDistCoeffs.size());
        std::string function = "removeDistortion";
        throw csm::Error(errorType, message, function);
      }

      double dk1 = opticalDistCoeffs[0];

      double den =
          1 +
          dk1 * dy * dy;  // r = dy*dy = distance from the focal plane center
      if (den == 0.0) {
        csm::Error::ErrorType errorType = csm::Error::ALGORITHM;
        std::string message =
            "Unable to remove distortion for LRO LROC NAC. Focal plane "
            "position " +
            std::to_string(dy);
        std::string function = "removeDistortion";
        throw csm::Error(errorType, message, function);
      }

      ux = dx;
      uy = dy / den;

      return;
    } break;

    // Compute undistorted focal plane coordinate given a distorted
    // coordinate set and the distortion coefficients along with an
    // x, and y offset as the fourth and fifth element
    case CAHVOR:
    {
      double shiftedDx = dx - opticalDistCoeffs[3];
      double shiftedDy = dy - opticalDistCoeffs[4];
      double rr = shiftedDx * shiftedDx + shiftedDy * shiftedDy;

      double dr = opticalDistCoeffs[0] +
                  (rr * (opticalDistCoeffs[1] + rr * opticalDistCoeffs[2]));

      ux = shiftedDx * (1.0 - dr);
      uy = shiftedDy * (1.0 - dr);
      ux += opticalDistCoeffs[3];
      uy += opticalDistCoeffs[4];
    }
    break;
    
    // Compute undistorted focal plane coordinate given distorted coordinates
    // with the radtan model. See computeRadTanDistortion() for more details.
    case RADTAN:
    {
      dx /= focalLength; dy /= focalLength; // Find normalized coordinates
      newtonRaphson(dx, dy, ux, uy, opticalDistCoeffs, distortionType, tolerance,
                    computeRadTanDistortion, radTanDistortionJacobian);
      ux *= focalLength; uy *= focalLength; // Convert back to pixel coordinates

    }
    break;

    // KPLO ShadowCam: single-coefficient Y-only cubic distortion.
    // Ported from isis/src/kplo/objs/ShadowCamCamera/ShadowCamDistortionMap.cpp.
    // Closed-form distorted -> undistorted: uy = dy * (1 + dk1 * dy^2);  ux = dx.
    case KPLOSHADOWCAM: {
      if (opticalDistCoeffs.size() != 1) {
        csm::Error::ErrorType errorType = csm::Error::INDEX_OUT_OF_RANGE;
        std::string message =
            "Distortion coefficients for KPLO ShadowCam must be of size 1, "
            "current size: " +
            std::to_string(opticalDistCoeffs.size());
        std::string function = "removeDistortion";
        throw csm::Error(errorType, message, function);
      }
      double dk1 = opticalDistCoeffs[0];
      ux = dx;
      uy = dy * (1.0 + dk1 * dy * dy);
      return;
    } break;

    // TGO CaSSIS rational model, distorted -> undistorted (CORR direction).
    // Ported from ISIS TgoCassisDistortionMap::SetFocalPlane. Coefficients are
    // 36 doubles: A1_corr, A2_corr, A3_corr, A1_dist, A2_dist, A3_dist (6 each).
    // Here we use the CORR triple (indices 0..17).
    case CASSIS: {
      if (opticalDistCoeffs.size() != 36) {
        csm::Error::ErrorType errorType = csm::Error::INDEX_OUT_OF_RANGE;
        std::string message =
            "Distortion coefficients for CaSSIS must be of size 36, "
            "current size: " +
            std::to_string(opticalDistCoeffs.size());
        std::string function = "removeDistortion";
        throw csm::Error(errorType, message, function);
      }
      // Outside the CCD the rational model is invalid; return input unchanged.
      if (fabs(dx) > cassisFocalBound || fabs(dy) > cassisFocalBound) {
        ux = dx;
        uy = dy;
        return;
      }
      const double *A1_corr = &opticalDistCoeffs[0];
      const double *A2_corr = &opticalDistCoeffs[6];
      const double *A3_corr = &opticalDistCoeffs[12];
      double divider = cassisChiDotA(dx, dy, A3_corr);
      ux = cassisChiDotA(dx, dy, A1_corr) / divider;
      uy = cassisChiDotA(dx, dy, A2_corr) / divider;
      return;
    } break;

    // LEGENDRE distortion model from New Horizons MVIC.
    // Uses Legendre polynomial cross-products with 20 coefficients per direction.
    // Coefficients: [20 x coeffs, 20 y coeffs, focalPlaneHalfX, focalPlaneHalfY]
    // Ported from ISIS NewHorizonsMvicFrameCameraDistortionMap::SetFocalPlane
    case LEGENDRE: {
      if (opticalDistCoeffs.size() != 42) {
        csm::Error::ErrorType errorType = csm::Error::INDEX_OUT_OF_RANGE;
        std::string message =
            "Distortion coefficients for Legendre must be of size 42 "
            "(20 x coeffs, 20 y coeffs, halfX, halfY), current size: " +
            std::to_string(opticalDistCoeffs.size());
        std::string function = "removeDistortion";
        throw csm::Error(errorType, message, function);
      }

      std::vector<double> xCoeffs(opticalDistCoeffs.begin(), opticalDistCoeffs.begin() + 20);
      std::vector<double> yCoeffs(opticalDistCoeffs.begin() + 20, opticalDistCoeffs.begin() + 40);
      double focalPlaneHalfX = opticalDistCoeffs[40];
      double focalPlaneHalfY = opticalDistCoeffs[41];

      // If outside detector bounds, return unchanged
      if (fabs(dx) > focalPlaneHalfX || fabs(dy) > focalPlaneHalfY) {
        ux = dx;
        uy = dy;
        return;
      }

      // Scale to [-1, 1] and negate (ISIS coordinate system)
      double xscaled = -dx / focalPlaneHalfX;
      double yscaled = -dy / focalPlaneHalfY;

      // Compute distortion corrections
      double deltax, deltay;
      computeLegendreDistortionCorrections(xscaled, yscaled, xCoeffs, yCoeffs, deltax, deltay);

      // Apply corrections
      xscaled += deltax;
      yscaled += deltay;

      // Scale back and negate
      ux = -xscaled * focalPlaneHalfX;
      uy = -yscaled * focalPlaneHalfY;
      return;
    } break;

    // LUNARORBITER is declared and emitted by ALE but not implemented here.
    case LUNARORBITER:
      throw csm::Error(csm::Error::UNSUPPORTED_FUNCTION,
                       "LUNARORBITER distortion is not implemented.",
                       "removeDistortion");
      break;

    // Throw on an unrecognized distortion type instead of silently ignoring it.
    default:
      throw csm::Error(csm::Error::UNSUPPORTED_FUNCTION,
                       "Unsupported distortion type: " +
                           std::to_string(static_cast<int>(distortionType)),
                       "removeDistortion");
      break;

  }
}

/**
 * @description Applies distortion model based on Line Scanner/Camera Sensor Model in use
 *
 * @param ux Undistorted x
 * @param uy Undistorted y
 * @param dx Resulting distorted x
 * @param dy Resulting distorted y
 * @param opticalDistCoeffs For both X and Y coefficients
 * @param desiredPrecision Amount of desired precision, set as 1.0E-6 by default
 * @param tolerance Accepted tolerance to permit in calculations, set as 1.0E-6 by 
 * default
 * 
 * @returns distortedPoint Newly distorted focal plane coordinates as an x, y
 * tuple 
 */
void applyDistortion(double ux, double uy, double &dx, double &dy,
                     std::vector<double> const& opticalDistCoeffs,
                     double focalLength,
                     DistortionType distortionType,
                     const double desiredPrecision, const double tolerance) {
  dx = ux;
  dy = uy;

  switch (distortionType) {
    // Compute distorted focal plane coordinate given undistorted
    // focal plane coordinates. This case works by iteratively adding distortion
    // until the new distorted point, r, undistorts to within a tolerance of the
    // original point, rp.
    case RADIAL: {
      double rp2 = (ux * ux) + (uy * uy);

      double rp = sqrt(rp2);
      // Compute first fractional distortion using rp
      double drOverR =
          opticalDistCoeffs[0] +
          (rp2 * (opticalDistCoeffs[1] + (rp2 * opticalDistCoeffs[2])));

      // Compute first distorted point estimate, r
      double r = rp + (drOverR * rp);
      double r_prev, r2_prev;
      int iteration = 0;

      do {
        // Don't get in an end-less loop.  This algorithm should
        // converge quickly.  If not then we are probably way outside
        // of the focal plane.  Just set the distorted position to the
        // undistorted position. Also, make sure the focal plane is less
        // than 1km, it is unreasonable for it to grow larger than that.
        if (iteration >= 20 || r > 1E9) {
          drOverR = 0.0;
          break;
        }

        r_prev = r;
        r2_prev = r * r;

        // Compute new fractional distortion:
        drOverR = opticalDistCoeffs[0] +
                  (r2_prev *
                   (opticalDistCoeffs[1] + (r2_prev * opticalDistCoeffs[2])));

        // Compute new estimate of r
        r = rp + (drOverR * r_prev);
        iteration++;
      } while (fabs(r - r_prev) > desiredPrecision);

      dx = ux / (1.0 - drOverR);
      dy = uy / (1.0 - drOverR);
      
    } break;
    case TRANSVERSE: {
      computeTransverseDistortion(ux, uy, dx, dy, opticalDistCoeffs);
    } break;

    case KAGUYALISM: {
      if (opticalDistCoeffs.size() != 10) {
        csm::Error::ErrorType errorType = csm::Error::INDEX_OUT_OF_RANGE;
        std::string message =
            "Distortion coefficients for Kaguya LISM must be of size 10, "
            "got: " +
            std::to_string(opticalDistCoeffs.size());
        std::string function = "applyDistortion";
        throw csm::Error(errorType, message, function);
      }

      double boresightX = opticalDistCoeffs[0];
      std::vector<double> odkx(opticalDistCoeffs.begin() + 1,
                               opticalDistCoeffs.begin() + 5);
      double boresightY = opticalDistCoeffs[5];
      std::vector<double> odky(opticalDistCoeffs.begin() + 6,
                               opticalDistCoeffs.begin() + 10);

      double xt = ux - boresightX;
      double yt = uy - boresightY;

      double xx, yy, r, rr, rrr, dr_x, dr_y;
      double xdistortion, ydistortion;
      double xdistorted, ydistorted;
      double xprevious, yprevious;

      xprevious = 1000000.0;
      yprevious = 1000000.0;

      double tolerance = 0.000001;
      bool bConverged = false;

      // Iterating to introduce distortion...
      // We stop when the difference between distorted coordinates
      // in successive iterations is below the given tolerance
      for (int i = 0; i < 50; i++) {
        xx = xt * xt;
        yy = yt * yt;
        rr = xx + yy;
        r = sqrt(rr);
        rrr = rr * r;

        // Radial distortion
        // dr is the radial distortion contribution
        dr_x = odkx[0] + odkx[1] * r + odkx[2] * rr + odkx[3] * rrr;
        dr_y = odky[0] + odky[1] * r + odky[2] * rr + odky[3] * rrr;

        // Distortion at the current point location
        xdistortion = dr_x;
        ydistortion = dr_y;

        // updated image coordinates
        xt = ux - xdistortion - boresightX;
        yt = uy - ydistortion - boresightY;

        // distorted point corrected for principal point
        xdistorted = xt;
        ydistorted = yt;

        // check for convergence
        if ((fabs(xt - xprevious) < tolerance) &&
            (fabs(yt - yprevious) < tolerance)) {
          bConverged = true;
          break;
        }

        xprevious = xt;
        yprevious = yt;
      }

      if (bConverged) {
        dx = xdistorted;
        dy = ydistorted;
      }
    } break;

    // The dawn distortion model is "reversed" from other distortion models. 
    // The apply function computes distorted coordinates as a
    // function of undistorted coordinates.
    case DAWNFC: {
      double r2;

      r2 = ux * ux + uy * uy;

      dx = ux * (1.0 + opticalDistCoeffs[0] * r2);
      dy = uy * (1.0 + opticalDistCoeffs[0] * r2);
    } break;

    // The LRO LROC NAC distortion model uses an iterative approach to go from
    // undistorted x,y to distorted x,y
    // Algorithm adapted from ISIS3 LRONarrowAngleDistortionMap.cpp
    case LROLROCNAC: {
      double yt = uy;

      double rr, dr;
      double ydistorted;
      double yprevious = 1000000.0;
      double tolerance = 1.0e-10;

      bool bConverged = false;

      if (opticalDistCoeffs.size() != 1) {
        csm::Error::ErrorType errorType = csm::Error::INDEX_OUT_OF_RANGE;
        std::string message =
            "Distortion coefficients for LRO LROC NAC must be of size 1, "
            "current size: " +
            std::to_string(opticalDistCoeffs.size());
        std::string function = "applyDistortion";
        throw csm::Error(errorType, message, function);
      }

      double dk1 = opticalDistCoeffs[0];

      // Owing to the odd distortion model employed in this sensor if |y| is >
      // 116.881145553046 then there is no root to find.  Further, the greatest
      // y that any measure on the sensor will actually distort to is less
      // than 20.  Thus, if any distorted measure is greater that that skip the
      // iterations.  The points isn't in the cube, and exactly how far outside
      // the cube is irrelevant.  Just let the camera model know its not in the
      // cube....
      if (fabs(uy) > 40) {  // if the point is way off the image.....
        dx = ux;
        dy = uy;
        return;
      }

      // iterating to introduce distortion (in sample only)...
      // we stop when the difference between distorted coordinate
      // in successive iterations is at or below the given tolerance
      for (int i = 0; i < 50; i++) {
        rr = yt * yt;

        //  dr is the radial distortion contribution
        dr = 1.0 + dk1 * rr;

        // distortion at the current sample location
        yt = uy * dr;

        // distorted sample
        ydistorted = yt;

        if (yt < -1e121)  // debug
          break;          // debug

        // check for convergence
        if (fabs(yt - yprevious) <= tolerance) {
          bConverged = true;
          break;
        }

        yprevious = yt;
      }

      if (bConverged) {
        dx = ux;
        dy = ydistorted;
      }

      return;
    } break;

    // KPLO ShadowCam: inverse (undistorted -> distorted) of
    //   uy = dy * (1 + dk1 * dy^2);  ux = dx
    // Solved via fixed-point iteration:
    //   yt_{n+1} = uy / (1 + dk1 * yt_n^2)
    // Ported from isis/src/kplo/objs/ShadowCamCamera/ShadowCamDistortionMap.cpp.
    case KPLOSHADOWCAM: {
      if (opticalDistCoeffs.size() != 1) {
        csm::Error::ErrorType errorType = csm::Error::INDEX_OUT_OF_RANGE;
        std::string message =
            "Distortion coefficients for KPLO ShadowCam must be of size 1, "
            "current size: " +
            std::to_string(opticalDistCoeffs.size());
        std::string function = "applyDistortion";
        throw csm::Error(errorType, message, function);
      }
      double dk1 = opticalDistCoeffs[0];
      double localTolerance = 1.0e-10;

      if (fabs(uy) > 40) {
        dx = ux;
        dy = uy;
        return;
      }

      double yt = uy;
      double rr, dr;
      double yprev = 1.0e6;
      bool converged = false;
      double ydistorted = uy;

      for (int i = 0; i < 50; i++) {
        rr = yt * yt;
        dr = 1.0 + dk1 * rr;
        yt = uy / dr;
        ydistorted = yt;
        if (fabs(yt - yprev) <= localTolerance) {
          converged = true;
          break;
        }
        yprev = yt;
      }

      dx = ux;
      dy = converged ? ydistorted : uy;
      return;
    } break;

    // TGO CaSSIS rational model, undistorted -> distorted (DIST direction).
    // Ported from ISIS TgoCassisDistortionMap::SetUndistortedFocalPlane. Uses the
    // DIST triple (indices 18..35) of the 36 coefficients. Closed form, no solver.
    case CASSIS: {
      if (opticalDistCoeffs.size() != 36) {
        csm::Error::ErrorType errorType = csm::Error::INDEX_OUT_OF_RANGE;
        std::string message =
            "Distortion coefficients for CaSSIS must be of size 36, "
            "current size: " +
            std::to_string(opticalDistCoeffs.size());
        std::string function = "applyDistortion";
        throw csm::Error(errorType, message, function);
      }
      if (fabs(ux) > cassisFocalBound || fabs(uy) > cassisFocalBound) {
        dx = ux;
        dy = uy;
        return;
      }
      const double *A1_dist = &opticalDistCoeffs[18];
      const double *A2_dist = &opticalDistCoeffs[24];
      const double *A3_dist = &opticalDistCoeffs[30];
      double divider = cassisChiDotA(ux, uy, A3_dist);
      dx = cassisChiDotA(ux, uy, A1_dist) / divider;
      dy = cassisChiDotA(ux, uy, A2_dist) / divider;
      return;
    } break;

    // Compute undistorted focal plane coordinate given a distorted
    // focal plane coordinate. This case works by iteratively adding distortion
    // until the new distorted point, r, undistorts to within a tolerance of the
    // original point, rp. Also applies an initial offset with an
    // x, and y offset as the fourth and fifth element
    // This is untested manually
    case CAHVOR:
    {
      double shiftedUx = ux - opticalDistCoeffs[3];
      double shiftedUy = uy - opticalDistCoeffs[4];
      double rp2 = (ux * ux) + (uy * uy);
      double rp = sqrt(rp2);
      // Compute first fractional distortion using rp
      double drOverR =
          opticalDistCoeffs[0] +
          (rp2 * (opticalDistCoeffs[1] + (rp2 * opticalDistCoeffs[2])));

      // Compute first distorted point estimate, r
      double r = rp + (drOverR * rp);
      double r_prev, r2_prev;
      int iteration = 0;

      do
      {
        // Don't get in an end-less loop.  This algorithm should
        // converge quickly.  If not then we are probably way outside
        // of the focal plane.  Just set the distorted position to the
        // undistorted position. Also, make sure the focal plane is less
        // than 1km, it is unreasonable for it to grow larger than that.
        if (iteration >= 20 || r > 1E9)
        {
          drOverR = 0.0;
          break;
        }

        r_prev = r;
        r2_prev = r * r;

        // Compute new fractional distortion:
        drOverR = opticalDistCoeffs[0] +
                  (r2_prev *
                    (opticalDistCoeffs[1] + (r2_prev * opticalDistCoeffs[2])));

        // Compute new estimate of r
        r = rp + (drOverR * r_prev);
        iteration++;
      } while (fabs(r - r_prev) > desiredPrecision);

      dx = shiftedUx / (1.0 - drOverR);
      dy = shiftedUy / (1.0 - drOverR);
      dx += opticalDistCoeffs[3];
      dy += opticalDistCoeffs[4];
    
    }
    break;
    
    // Compute distorted focal plane coordinate given undistorted coordinates
    // with the RADTAN model. See computeRadTanDistortion() for more details.
    case RADTAN:
    {
      ux /= focalLength; uy /= focalLength; // Find normalized coordinates
      computeRadTanDistortion(ux, uy, dx, dy, opticalDistCoeffs);
      dx *= focalLength; dy *= focalLength; // Convert back to pixel coordinates
    }
    break;

    // LEGENDRE distortion model from New Horizons MVIC.
    // Uses Legendre polynomial cross-products with 20 coefficients per direction.
    // Coefficients: [20 x coeffs, 20 y coeffs, focalPlaneHalfX, focalPlaneHalfY]
    // Ported from ISIS NewHorizonsMvicFrameCameraDistortionMap::SetUndistortedFocalPlane
    case LEGENDRE: {
      if (opticalDistCoeffs.size() != 42) {
        csm::Error::ErrorType errorType = csm::Error::INDEX_OUT_OF_RANGE;
        std::string message =
            "Distortion coefficients for Legendre must be of size 42 "
            "(20 x coeffs, 20 y coeffs, halfX, halfY), current size: " +
            std::to_string(opticalDistCoeffs.size());
        std::string function = "applyDistortion";
        throw csm::Error(errorType, message, function);
      }

      std::vector<double> xCoeffs(opticalDistCoeffs.begin(), opticalDistCoeffs.begin() + 20);
      std::vector<double> yCoeffs(opticalDistCoeffs.begin() + 20, opticalDistCoeffs.begin() + 40);
      double focalPlaneHalfX = opticalDistCoeffs[40];
      double focalPlaneHalfY = opticalDistCoeffs[41];

      // Scale to [-1, 1] and negate (ISIS coordinate system)
      double uxScaled = -ux / focalPlaneHalfX;
      double uyScaled = -uy / focalPlaneHalfY;

      double xtScaled = uxScaled;
      double ytScaled = uyScaled;

      double xScaledPrevious = 1000000.0;
      double yScaledPrevious = 1000000.0;

      double localTolerance = 0.000001;
      bool bConverged = false;

      // Iteratively apply distortion
      for (int i = 0; i < 50; i++) {
        double xScaledDistortion, yScaledDistortion;
        computeLegendreDistortionCorrections(xtScaled, ytScaled, xCoeffs, yCoeffs,
                                             xScaledDistortion, yScaledDistortion);

        // Update scaled image coordinates
        xtScaled = uxScaled - xScaledDistortion;
        ytScaled = uyScaled - yScaledDistortion;

        // Check for convergence
        if (fabs(xtScaled - xScaledPrevious) <= localTolerance &&
            fabs(ytScaled - yScaledPrevious) <= localTolerance) {
          bConverged = true;
          break;
        }

        xScaledPrevious = xtScaled;
        yScaledPrevious = ytScaled;
      }

      if (bConverged) {
        // Scale back and negate
        dx = -xtScaled * focalPlaneHalfX;
        dy = -ytScaled * focalPlaneHalfY;
      } else {
        // If not converged, return undistorted coordinates
        dx = ux;
        dy = uy;
      }
      return;
    } break;

    // LUNARORBITER is declared and emitted by ALE but not implemented here.
    case LUNARORBITER:
      throw csm::Error(csm::Error::UNSUPPORTED_FUNCTION,
                       "LUNARORBITER distortion is not implemented.",
                       "applyDistortion");
      break;

    // Throw on an unrecognized distortion type instead of silently ignoring it.
    default:
      throw csm::Error(csm::Error::UNSUPPORTED_FUNCTION,
                       "Unsupported distortion type: " +
                           std::to_string(static_cast<int>(distortionType)),
                       "applyDistortion");
      break;

  }
}
