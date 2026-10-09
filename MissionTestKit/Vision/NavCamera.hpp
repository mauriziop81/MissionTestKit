// ======================================================================
// \title  NavCamera.hpp
// \brief  Downward navigation camera with feature-tracking visual odometry
//
// The camera renders a grayscale image of the procedural terrain below the
// vehicle (surface texture, pebbles, rocks, relief shading by the sun, dust
// haze, sensor noise) and tracks ground features from one image to the next
// (Shi-Tomasi corners, patch matching with sub-pixel refinement, least-squares
// fit of translation and rotation with outlier rejection). The pixel motion is
// scaled to meters with the measured rangefinder distance; if the rangefinder
// fails, with its last distance carried on by the zoom of the pictures (as long
// as the features stay tracked). Like on Ingenuity,
// the solution is lost over featureless ground, in a dust storm, at night or
// when the rotors raise dust close to the ground.
//
// Simplification: the image is roll/pitch stabilized (perfect de-rotation).
// ======================================================================

#ifndef MissionTestKit_NavCamera_HPP
#define MissionTestKit_NavCamera_HPP

#include <Fw/FPrimeBasicTypes.hpp>

#include "MissionTestKit/Terrain/Terrain.hpp"

namespace MissionTestKit {

class NavCamera {
  public:
    //! Image width and height [px]
    static constexpr U32 SIZE = 96;
    //! Full field of view [rad] (60 deg)
    static constexpr F32 FOV = 1.0471976f;
    //! Candidate features are searched on a GRID x GRID grid of image cells
    static constexpr U32 GRID = 8;
    //! Maximum number of tracked features
    static constexpr U32 MAX_FEATURES = GRID * GRID;
    //! Half size of the matched patches [px]
    static constexpr I32 HALF_PATCH = 3;
    //! Search radius around the predicted position [px]
    static constexpr I32 SEARCH = 9;
    //! Standard deviation of the picture after the automatic gain [gray levels]
    static constexpr F64 TARGET_STDDEV = 40.0;
    //! Largest automatic gain
    static constexpr F64 MAX_GAIN = 6.0;

    //! What the camera looks at (true values from the simulator)
    struct Scene {
        F64 x;                //!< Camera east position [m]
        F64 y;                //!< Camera north position [m]
        F32 height;           //!< Camera height above the ground [m]
        F32 yaw;              //!< Camera heading, counterclockwise from east [rad]
        F32 sunDirection[3];  //!< Unit vector towards the sun (east, north, up)
        F32 contrast;         //!< Contrast left by dust and haze [0..1]
        F32 noise;            //!< Sensor noise standard deviation [gray levels]
    };

    //! Visual odometry solution
    struct Output {
        bool valid;    //!< Enough features tracked
        U32 tracked;   //!< Features tracked and consistent with the motion
        U32 detected;  //!< Features detected in the image
        F32 x;         //!< East position [m]
        F32 y;         //!< North position [m]
        F32 vx;        //!< East speed [m/s]
        F32 vy;        //!< North speed [m/s]
        F32 yaw;       //!< Heading [rad]
    };

    NavCamera();

    //! Restart the odometry from a known pose (alignment on the landing pad)
    void reset(F32 x, F32 y, F32 yaw, U32 seed);

    //! No picture this period (camera off): the next picture must not be matched with an old one
    void invalidate();

    //! Take a picture and update the visual odometry
    //! \param range measured distance to the ground (scales the image motion)
    //! \param dt time since the previous picture [s]
    Output update(const Terrain& terrain,
                  const Scene& scene,
                  F32 range,
                  bool rangeValid,
                  F32 dt,
                  U32 minFeatures,
                  F32 featureThreshold);

    //! Last picture (SIZE x SIZE, row 0 is forward)
    const U8* getImage() const;

    //! Positions of the features tracked in the last picture [row, column] pairs
    const F32* getTracked(U32& count) const;

    //! Last solution
    const Output& getOutput() const;

  private:
    //! Render the image of the terrain
    void render(const Terrain& terrain, const Scene& scene);

    //! Shi-Tomasi corner response (smallest eigenvalue of the structure tensor)
    F32 cornerness(const U8* image, I32 row, I32 col) const;

    //! Detect the features of the current image
    void detect(F32 threshold);

    //! Sum of squared differences between two patches (current image at a sub-integer position)
    F32 patchDistance(I32 r0, I32 c0, I32 r1, I32 c1) const;

    //! Track a feature of the previous image into the current one; maxDistance is the largest
    //! ratio between the best patch distance and the average distance over the search window
    bool track(F32 row, F32 col, F32 predRow, F32 predCol, F32 maxDistance, F32& outRow, F32& outCol) const;

    //! Gaussian noise
    F32 gaussian();

    U8 m_image[SIZE * SIZE];
    U8 m_previous[SIZE * SIZE];
    F32 m_heights[(SIZE + 1) * (SIZE + 1)];  //!< Terrain heights of the last picture (shading)
    F32 m_raw[SIZE * SIZE];                  //!< Picture before the automatic gain
    bool m_hasPrevious;
    F32 m_features[MAX_FEATURES][2];  //!< Features detected in the previous image
    U32 m_featureCount;
    F32 m_tracked[MAX_FEATURES][2];  //!< Features tracked in the current image
    U32 m_trackedCount;
    F32 m_gain;         //!< Automatic gain of the last picture
    F32 m_shift[2];     //!< Last image motion [px] (prediction for the next one)
    F32 m_scaleHeight;  //!< Camera height that scales the image motion [m]
    bool m_scaleKnown;  //!< The scale height is known (measured, or carried on by the zoom)
    Output m_output;
    U32 m_rng;
};

}  // namespace MissionTestKit

#endif
