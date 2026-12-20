// Copyright 1996-2026 Cyberbotics Ltd.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     https://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef WB_WREN_NAVIGATION_GIZMO_HPP
#define WB_WREN_NAVIGATION_GIZMO_HPP

#include "WbRotation.hpp"
#include "WbVector3.hpp"

struct WrOverlay;
struct WrTexture2d;
struct WrViewport;

//
// Description: Interactive top-right circular X/Y/Z orientation gizmo rendered as a WREN overlay.
//
class WbWrenNavigationGizmo {
public:
  enum Axis { NONE = -1, POS_X = 0, NEG_X = 1, POS_Y = 2, NEG_Y = 3, POS_Z = 4, NEG_Z = 5, AXIS_COUNT = 6 };

  WbWrenNavigationGizmo();
  ~WbWrenNavigationGizmo();

  void attachToViewport(WrViewport *viewport);
  void setVisible(bool visible);
  bool isVisible() const { return mIsVisible; }

  // Updates overlay placement when the viewport resizes (logical pixel dimensions).
  void resize(int viewportWidth, int viewportHeight);

  // Re-renders and uploads the gizmo texture only when orientation, hover state, or size changed.
  void update(const WbRotation &cameraOrientation, int viewportWidth, int viewportHeight);

  // Hit-testing in logical 3D-view pixel coordinates (origin top-left).
  bool contains(int x, int y) const;
  Axis hitTestAxis(int x, int y) const;

  // Returns true if hover state changed (caller should trigger renderLater()).
  bool setHovered(Axis hoveredAxis, bool hoveredBackdrop);

  static WbVector3 axisVector(Axis axis);

private:
  struct ProjectedAxis {
    Axis axis;
    double nx;
    double ny;
    double depth;
  };

  void computeProjection(const WbRotation &cameraOrientation);
  void updatePlacement(int viewportWidth, int viewportHeight);
  void renderAndUpload();

  WrViewport *mViewport;
  WrOverlay *mOverlay;
  WrTexture2d *mTexture;

  bool mIsVisible;
  bool mHasValidPlacement;
  int mViewportWidth;
  int mViewportHeight;
  int mSize;
  int mLeft;
  int mTop;

  WbRotation mLastOrientation;
  Axis mHoveredAxis;
  bool mHoveredBackdrop;
  Axis mLastHoveredAxis;
  bool mLastHoveredBackdrop;
  bool mNeedsRedraw;

  ProjectedAxis mProjectedAxes[AXIS_COUNT];
};

#endif
