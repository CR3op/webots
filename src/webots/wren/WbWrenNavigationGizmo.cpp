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

#include "WbWrenNavigationGizmo.hpp"

#include "WbWrenOpenGlContext.hpp"
#include "WbWrenShaders.hpp"

#include <wren/gl_state.h>
#include <wren/overlay.h>
#include <wren/texture.h>
#include <wren/texture_2d.h>
#include <wren/viewport.h>

#include <QtGui/QColor>
#include <QtGui/QFont>
#include <QtGui/QImage>
#include <QtGui/QPainter>
#include <QtGui/QRadialGradient>

#include <algorithm>
#include <cmath>
#include <vector>

namespace {
  const int DEFAULT_SIZE = 104;
  const int MARGIN = 14;
  const int MIN_VIEWPORT_SIZE = 80;
  const int TEXTURE_SIZE = 208;
  const double CENTER = TEXTURE_SIZE * 0.5;
  const double ARM_LENGTH = TEXTURE_SIZE * 0.30;
  const double BACKDROP_RADIUS = TEXTURE_SIZE * 0.45;
  const double HIT_BACKDROP_RATIO = 0.47;
  const double POS_HANDLE_RADIUS = 18.0;
  const double NEG_HANDLE_RADIUS = 14.0;
  const double POS_HIT_RADIUS = 22.0;
  const double NEG_HIT_RADIUS = 19.0;

  bool isPositiveAxis(WbWrenNavigationGizmo::Axis axis) {
    return axis == WbWrenNavigationGizmo::POS_X || axis == WbWrenNavigationGizmo::POS_Y || axis == WbWrenNavigationGizmo::POS_Z;
  }

  QColor axisColor(WbWrenNavigationGizmo::Axis axis, bool front) {
    switch (axis) {
      case WbWrenNavigationGizmo::POS_X:
      case WbWrenNavigationGizmo::NEG_X:
        return front ? QColor(230, 69, 83) : QColor(158, 46, 57);
      case WbWrenNavigationGizmo::POS_Y:
      case WbWrenNavigationGizmo::NEG_Y:
        return front ? QColor(98, 184, 57) : QColor(66, 126, 38);
      case WbWrenNavigationGizmo::POS_Z:
      case WbWrenNavigationGizmo::NEG_Z:
        return front ? QColor(60, 140, 231) : QColor(40, 96, 160);
      default:
        return QColor(180, 180, 180);
    }
  }

  QString axisLabel(WbWrenNavigationGizmo::Axis axis) {
    switch (axis) {
      case WbWrenNavigationGizmo::POS_X:
        return QStringLiteral("X");
      case WbWrenNavigationGizmo::NEG_X:
        return QStringLiteral("-X");
      case WbWrenNavigationGizmo::POS_Y:
        return QStringLiteral("Y");
      case WbWrenNavigationGizmo::NEG_Y:
        return QStringLiteral("-Y");
      case WbWrenNavigationGizmo::POS_Z:
        return QStringLiteral("Z");
      case WbWrenNavigationGizmo::NEG_Z:
        return QStringLiteral("-Z");
      default:
        return QString();
    }
  }

  // Compensate for overlay.frag computing mix(vec4(0), texColor, texColor.a) = vec4(rgb * a, a * a)
  // when blending premultiplied alpha with (GL_ONE, GL_ONE_MINUS_SRC_ALPHA).
  void applyOverlayAlphaCompensation(QImage &image) {
    static unsigned char alphaLut[256];
    static double invSqrtLut[256];
    static bool lutInitialized = false;
    if (!lutInitialized) {
      alphaLut[0] = 0;
      invSqrtLut[0] = 0.0;
      for (int a = 1; a < 256; ++a) {
        const double sqrtA = std::sqrt(static_cast<double>(a) / 255.0);
        alphaLut[a] = static_cast<unsigned char>(std::min(255, static_cast<int>(std::lround(sqrtA * 255.0))));
        invSqrtLut[a] = 1.0 / sqrtA;
      }
      lutInitialized = true;
    }

    const int h = image.height();
    const int w = image.width();
    for (int y = 0; y < h; ++y) {
      QRgb *row = reinterpret_cast<QRgb *>(image.scanLine(y));
      for (int x = 0; x < w; ++x) {
        const QRgb px = row[x];
        const int a = qAlpha(px);
        if (a == 0)
          continue;
        const double scale = invSqrtLut[a];
        const int rOut = std::min(255, static_cast<int>(std::lround(qRed(px) * scale)));
        const int gOut = std::min(255, static_cast<int>(std::lround(qGreen(px) * scale)));
        const int bOut = std::min(255, static_cast<int>(std::lround(qBlue(px) * scale)));
        row[x] = qRgba(rOut, gOut, bOut, alphaLut[a]);
      }
    }
  }
}  // namespace

WbWrenNavigationGizmo::WbWrenNavigationGizmo() :
  mViewport(NULL),
  mOverlay(NULL),
  mTexture(NULL),
  mIsVisible(false),
  mHasValidPlacement(false),
  mViewportWidth(0),
  mViewportHeight(0),
  mSize(DEFAULT_SIZE),
  mLeft(0),
  mTop(MARGIN),
  mHoveredAxis(NONE),
  mHoveredBackdrop(false),
  mLastHoveredAxis(NONE),
  mLastHoveredBackdrop(false),
  mNeedsRedraw(true) {
  for (int i = 0; i < AXIS_COUNT; ++i) {
    mProjectedAxes[i].axis = static_cast<Axis>(i);
    mProjectedAxes[i].nx = 0.0;
    mProjectedAxes[i].ny = 0.0;
    mProjectedAxes[i].depth = 0.0;
  }

  WbWrenOpenGlContext::makeWrenCurrent();

  std::vector<char> initialData(TEXTURE_SIZE * TEXTURE_SIZE * 4, 0);
  mTexture = wr_texture_2d_new();
  wr_texture_set_size(WR_TEXTURE(mTexture), TEXTURE_SIZE, TEXTURE_SIZE);
  wr_texture_set_internal_format(WR_TEXTURE(mTexture), WR_TEXTURE_INTERNAL_FORMAT_RGBA8);
  wr_texture_set_translucent(WR_TEXTURE(mTexture), true);
  wr_texture_2d_set_cache_persistency(mTexture, true);
  wr_texture_2d_set_data(mTexture, initialData.data());
  wr_texture_setup(WR_TEXTURE(mTexture));

  mOverlay = wr_overlay_new();
  wr_overlay_set_visible(mOverlay, false);
  wr_overlay_set_order(mOverlay, 5000);
  wr_overlay_set_program(mOverlay, WbWrenShaders::overlayShader());
  wr_overlay_set_texture(mOverlay, WR_TEXTURE(mTexture));
  wr_overlay_set_texture_flip_vertical(mOverlay, true);
  wr_overlay_set_border_active(mOverlay, false);
  const float transparent[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  wr_overlay_set_background_color(mOverlay, transparent);
  wr_overlay_set_translucency(mOverlay, true);
  wr_overlay_set_use_premultiplied_alpha_textures(mOverlay, true);
  wr_overlay_enable_interpolation(mOverlay, true);
  wr_overlay_enable_mip_maps(mOverlay, false);
  wr_overlay_set_cache_persistency(mOverlay, true);

  WbWrenOpenGlContext::doneWren();
}

WbWrenNavigationGizmo::~WbWrenNavigationGizmo() {
  if (!wr_gl_state_is_initialized())
    return;

  WbWrenOpenGlContext::makeWrenCurrent();
  if (mViewport && mOverlay)
    wr_viewport_detach_overlay(mViewport, mOverlay);
  if (mOverlay)
    wr_overlay_delete(mOverlay);
  if (mTexture)
    wr_texture_delete(WR_TEXTURE(mTexture));
  WbWrenOpenGlContext::doneWren();
}

void WbWrenNavigationGizmo::attachToViewport(WrViewport *viewport) {
  if (mViewport && mOverlay)
    wr_viewport_detach_overlay(mViewport, mOverlay);
  mViewport = viewport;
  if (mViewport && mOverlay)
    wr_viewport_attach_overlay(mViewport, mOverlay);
}

void WbWrenNavigationGizmo::setVisible(bool visible) {
  mIsVisible = visible;
  if (mOverlay)
    wr_overlay_set_visible(mOverlay, visible && mHasValidPlacement);
}

void WbWrenNavigationGizmo::resize(int viewportWidth, int viewportHeight) {
  updatePlacement(viewportWidth, viewportHeight);
}

void WbWrenNavigationGizmo::updatePlacement(int viewportWidth, int viewportHeight) {
  mViewportWidth = viewportWidth;
  mViewportHeight = viewportHeight;

  if (viewportWidth < MIN_VIEWPORT_SIZE || viewportHeight < MIN_VIEWPORT_SIZE) {
    mHasValidPlacement = false;
    if (mOverlay)
      wr_overlay_set_visible(mOverlay, false);
    return;
  }

  mSize = qMin(DEFAULT_SIZE, qMin(viewportWidth, viewportHeight) / 2);
  mLeft = qMax(0, viewportWidth - mSize - MARGIN);
  mTop = qMax(0, MARGIN);
  mHasValidPlacement = true;

  if (mOverlay) {
    wr_overlay_set_position(mOverlay, static_cast<float>(mLeft) / viewportWidth, static_cast<float>(mTop) / viewportHeight);
    wr_overlay_set_size(mOverlay, static_cast<float>(mSize) / viewportWidth, static_cast<float>(mSize) / viewportHeight);
    wr_overlay_set_visible(mOverlay, mIsVisible);
  }
}

void WbWrenNavigationGizmo::update(const WbRotation &cameraOrientation, int viewportWidth, int viewportHeight) {
  if (!mIsVisible)
    return;

  if (viewportWidth != mViewportWidth || viewportHeight != mViewportHeight)
    updatePlacement(viewportWidth, viewportHeight);

  if (!mHasValidPlacement)
    return;

  const bool orientationChanged = mNeedsRedraw || cameraOrientation != mLastOrientation;
  const bool hoverChanged = mHoveredAxis != mLastHoveredAxis || mHoveredBackdrop != mLastHoveredBackdrop;
  if (!orientationChanged && !hoverChanged)
    return;

  computeProjection(cameraOrientation);
  renderAndUpload();

  mLastOrientation = cameraOrientation;
  mLastHoveredAxis = mHoveredAxis;
  mLastHoveredBackdrop = mHoveredBackdrop;
  mNeedsRedraw = false;
}

bool WbWrenNavigationGizmo::contains(int x, int y) const {
  if (!mIsVisible || !mHasValidPlacement || mSize <= 0)
    return false;
  const double dx = x - (mLeft + mSize * 0.5);
  const double dy = y - (mTop + mSize * 0.5);
  const double radius = mSize * HIT_BACKDROP_RATIO;
  return dx * dx + dy * dy <= radius * radius;
}

WbWrenNavigationGizmo::Axis WbWrenNavigationGizmo::hitTestAxis(int x, int y) const {
  if (!mIsVisible || !mHasValidPlacement || mSize <= 0)
    return NONE;

  const double scale = static_cast<double>(TEXTURE_SIZE) / mSize;
  const double tx = (x - mLeft) * scale;
  const double ty = (y - mTop) * scale;

  // Iterate front-to-back (descending depth) so overlapping handles pick the frontmost one.
  for (int i = AXIS_COUNT - 1; i >= 0; --i) {
    const ProjectedAxis &pa = mProjectedAxes[i];
    const double px = CENTER + pa.nx * ARM_LENGTH;
    const double py = CENTER - pa.ny * ARM_LENGTH;
    const double dx = tx - px;
    const double dy = ty - py;
    const double hitRadius = isPositiveAxis(pa.axis) ? POS_HIT_RADIUS : NEG_HIT_RADIUS;
    if (dx * dx + dy * dy <= hitRadius * hitRadius)
      return pa.axis;
  }
  return NONE;
}

bool WbWrenNavigationGizmo::setHovered(Axis hoveredAxis, bool hoveredBackdrop) {
  if (hoveredAxis == mHoveredAxis && hoveredBackdrop == mHoveredBackdrop)
    return false;
  mHoveredAxis = hoveredAxis;
  mHoveredBackdrop = hoveredBackdrop;
  return true;
}

WbVector3 WbWrenNavigationGizmo::axisVector(Axis axis) {
  switch (axis) {
    case POS_X:
      return WbVector3(1.0, 0.0, 0.0);
    case NEG_X:
      return WbVector3(-1.0, 0.0, 0.0);
    case POS_Y:
      return WbVector3(0.0, 1.0, 0.0);
    case NEG_Y:
      return WbVector3(0.0, -1.0, 0.0);
    case POS_Z:
      return WbVector3(0.0, 0.0, 1.0);
    case NEG_Z:
      return WbVector3(0.0, 0.0, -1.0);
    default:
      return WbVector3(0.0, 0.0, 0.0);
  }
}

void WbWrenNavigationGizmo::computeProjection(const WbRotation &cameraOrientation) {
  // Webots uses FLU camera coordinates: right() is +Y (camera left), so screen right is -right().
  const WbVector3 camRight = -cameraOrientation.right();
  const WbVector3 camUp = cameraOrientation.up();
  const WbVector3 camBack = -cameraOrientation.direction();

  for (int i = 0; i < AXIS_COUNT; ++i) {
    const Axis axis = static_cast<Axis>(i);
    const WbVector3 v = axisVector(axis);
    mProjectedAxes[i].axis = axis;
    mProjectedAxes[i].nx = v.dot(camRight);
    mProjectedAxes[i].ny = v.dot(camUp);
    mProjectedAxes[i].depth = v.dot(camBack);
  }

  std::sort(mProjectedAxes, mProjectedAxes + AXIS_COUNT,
            [](const ProjectedAxis &a, const ProjectedAxis &b) { return a.depth < b.depth; });
}

void WbWrenNavigationGizmo::renderAndUpload() {
  QImage image(TEXTURE_SIZE, TEXTURE_SIZE, QImage::Format_ARGB32_Premultiplied);
  image.fill(Qt::transparent);

  QPainter painter(&image);
  painter.setRenderHint(QPainter::Antialiasing, true);
  painter.setRenderHint(QPainter::TextAntialiasing, true);

  // Subtle shaded translucent circular backdrop.
  QRadialGradient backdrop(QPointF(CENTER - BACKDROP_RADIUS * 0.25, CENTER - BACKDROP_RADIUS * 0.25), BACKDROP_RADIUS * 1.35);
  backdrop.setColorAt(0.0, QColor(55, 60, 70, mHoveredBackdrop ? 168 : 112));
  backdrop.setColorAt(1.0, QColor(22, 25, 32, mHoveredBackdrop ? 185 : 132));
  painter.setBrush(backdrop);
  painter.setPen(QPen(QColor(255, 255, 255, mHoveredBackdrop ? 90 : 48), 1.5));
  painter.drawEllipse(QPointF(CENTER, CENTER), BACKDROP_RADIUS, BACKDROP_RADIUS);

  QFont font(QStringLiteral("Sans"));
  font.setBold(true);

  // Draw handles back-to-front (mProjectedAxes is sorted ascending by depth).
  for (int i = 0; i < AXIS_COUNT; ++i) {
    const ProjectedAxis &pa = mProjectedAxes[i];
    const bool positive = isPositiveAxis(pa.axis);
    const bool front = pa.depth >= -0.05;
    const bool hovered = pa.axis == mHoveredAxis;
    QColor color = axisColor(pa.axis, front || hovered);
    if (hovered)
      color = color.lighter(115);

    const QPointF endPoint(CENTER + pa.nx * ARM_LENGTH, CENTER - pa.ny * ARM_LENGTH);

    if (positive) {
      painter.setPen(QPen(color, 4.6, Qt::SolidLine, Qt::RoundCap));
      painter.drawLine(QPointF(CENTER, CENTER), endPoint);

      painter.setBrush(color);
      painter.setPen(hovered ? QPen(Qt::white, 2.5) : Qt::NoPen);
      painter.drawEllipse(endPoint, POS_HANDLE_RADIUS, POS_HANDLE_RADIUS);

      font.setPixelSize(20);
      painter.setFont(font);
      painter.setPen(front || hovered ? Qt::white : QColor(235, 235, 235));
      const QRectF textRect(endPoint.x() - POS_HANDLE_RADIUS, endPoint.y() - POS_HANDLE_RADIUS, POS_HANDLE_RADIUS * 2.0,
                            POS_HANDLE_RADIUS * 2.0);
      painter.drawText(textRect, Qt::AlignCenter, axisLabel(pa.axis));
    } else {
      if (hovered) {
        painter.setBrush(color);
        painter.setPen(QPen(Qt::white, 2.5));
      } else {
        painter.setBrush(QColor(color.red(), color.green(), color.blue(), front ? 68 : 34));
        painter.setPen(QPen(color, 3.0));
      }
      painter.drawEllipse(endPoint, NEG_HANDLE_RADIUS, NEG_HANDLE_RADIUS);

      if (hovered) {
        font.setPixelSize(13);
        painter.setFont(font);
        painter.setPen(Qt::white);
        const QRectF textRect(endPoint.x() - NEG_HANDLE_RADIUS, endPoint.y() - NEG_HANDLE_RADIUS, NEG_HANDLE_RADIUS * 2.0,
                              NEG_HANDLE_RADIUS * 2.0);
        painter.drawText(textRect, Qt::AlignCenter, axisLabel(pa.axis));
      }
    }
  }

  painter.end();
  applyOverlayAlphaCompensation(image);

  WbWrenOpenGlContext::makeWrenCurrent();
  wr_texture_change_data(WR_TEXTURE(mTexture), image.bits(), 0, 0, TEXTURE_SIZE, TEXTURE_SIZE);
  WbWrenOpenGlContext::doneWren();
}
