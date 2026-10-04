#include "pcdnav/core.hpp"
#include "pcdnav/native_output.hpp"

#include <vtkActor.h>
#include <vtkAxesActor.h>
#include <vtkCamera.h>
#include <vtkInteractorStyleTrackballCamera.h>
#include <vtkCellArray.h>
#include <vtkImageActor.h>
#include <vtkImageData.h>
#include <vtkImageProperty.h>
#include <vtkNew.h>
#include <vtkPointData.h>
#include <vtkPoints.h>
#include <vtkPNGWriter.h>
#include <vtkPolyData.h>
#include <vtkPolyDataMapper.h>
#include <vtkProperty.h>
#include <vtkRenderWindow.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkRenderer.h>
#include <vtkTextActor.h>
#include <vtkTextProperty.h>
#include <vtkUnsignedCharArray.h>
#include <vtkWindowToImageFilter.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <system_error>

namespace pcdnav {
namespace {

constexpr size_t kMaxCloudPoints = 220000;
constexpr size_t kMaxMapCells = 120000;

using Rgb = std::array<unsigned char, 3>;

struct Bounds {
  double min_x = std::numeric_limits<double>::infinity();
  double min_y = std::numeric_limits<double>::infinity();
  double min_z = std::numeric_limits<double>::infinity();
  double max_x = -std::numeric_limits<double>::infinity();
  double max_y = -std::numeric_limits<double>::infinity();
  double max_z = -std::numeric_limits<double>::infinity();

  void add(double x, double y, double z) {
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) return;
    min_x = std::min(min_x, x);
    min_y = std::min(min_y, y);
    min_z = std::min(min_z, z);
    max_x = std::max(max_x, x);
    max_y = std::max(max_y, y);
    max_z = std::max(max_z, z);
  }

  bool valid() const { return std::isfinite(min_x) && std::isfinite(max_x); }
  double span() const {
    return valid() ? std::max({max_x - min_x, max_y - min_y, max_z - min_z, 1.0}) : 1.0;
  }
};

const char* regionName(uint8_t region) {
  switch (region) {
    case 0: return "可通行";
    case 1: return "致命障碍";
    case 2: return "低障";
    case 3: return "高空实体";
    case 4: return "膨胀区";
    case 5: return "未知空间";
    case 6: return "地形超限";
    case 7: return "待定高度占据";
    default: return "未定义";
  }
}

Rgb regionColor(uint8_t region) {
  switch (region) {
    case 0: return {70, 190, 115};
    case 1: return {238, 78, 70};
    case 2: return {245, 163, 54};
    case 3: return {180, 102, 235};
    case 4: return {235, 207, 72};
    case 5: return {62, 70, 82};
    case 6: return {210, 75, 190};
    case 7: return {188, 198, 212};
    default: return {200, 200, 200};
  }
}

Rgb heightColor(double value, double min_value, double max_value) {
  const double t = std::clamp((value - min_value) / std::max(1e-6, max_value - min_value), 0.0, 1.0);
  return {static_cast<unsigned char>(255.0 * std::clamp(1.5 * t - 0.2, 0.0, 1.0)),
          static_cast<unsigned char>(255.0 * std::clamp(1.0 - std::abs(t - 0.5) * 2.0, 0.0, 1.0)),
          static_cast<unsigned char>(255.0 * std::clamp(1.2 - 1.5 * t, 0.0, 1.0))};
}

double valueAt(const std::vector<double>& values, size_t index, double fallback) {
  return index < values.size() && std::isfinite(values[index]) ? values[index] : fallback;
}

uint8_t regionAt(const Costmap& cm, size_t index) {
  return index < cm.region.size() ? cm.region[index] : 5;
}

uint8_t baseRegionAt(const Costmap& cm, size_t index) {
  return index < cm.base_region.size() ? cm.base_region[index] : regionAt(cm, index);
}

constexpr uint8_t regionBit(uint8_t region) {
  return region <= 7U ? static_cast<uint8_t>(uint8_t{1} << region) : 0;
}

bool hasLayerMask(const Costmap& cm) {
  return cm.layer_mask.size() == static_cast<size_t>(cm.rows) * static_cast<size_t>(cm.cols);
}

uint8_t layersAt(const Costmap& cm, size_t index, bool use_base_region) {
  uint8_t layers = 0;
  if (hasLayerMask(cm) && index < cm.layer_mask.size()) {
    layers = cm.layer_mask[index];
  } else {
    layers = regionBit(use_base_region ? baseRegionAt(cm, index) : regionAt(cm, index));
  }
  // 膨胀层是独立诊断层；即使旧导出未将其合入 layer_mask 也能单独显示。
  if (index < cm.inflated.size() && cm.inflated[index]) layers |= regionBit(4);
  return layers;
}

uint8_t visibleRegionAt(const Costmap& cm, size_t index, uint8_t region_mask,
                        bool use_base_region) {
  const uint8_t visible_layers = static_cast<uint8_t>(layersAt(cm, index, use_base_region) & region_mask);
  // 先显示实际高度障碍，随后才是诊断层、底图与未知层。关闭高优先级类别后，
  // 同一 XY 的下一可见层自然露出。
  constexpr std::array<uint8_t, 8> kPriority = {1, 2, 7, 3, 6, 4, 0, 5};
  for (uint8_t region : kPriority) {
    if ((visible_layers & regionBit(region)) != 0) return region;
  }
  return 255;
}

bool regionVisible(uint8_t region, uint8_t region_mask) {
  return region <= 7U && (region_mask & regionBit(region)) != 0;
}

void addCloud(vtkRenderer* renderer, const CloudPtr& cloud, const Rgb& color,
              double opacity, int point_size, Bounds& bounds, size_t* shown = nullptr,
              bool color_by_height = false, const Bounds* display_focus = nullptr,
              size_t maximum_points = kMaxCloudPoints) {
  if (shown) *shown = 0;
  if (!cloud || cloud->empty()) return;

  const auto visible = [&](const PointT& point) {
    return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z) &&
        (!display_focus || (point.x >= display_focus->min_x && point.x <= display_focus->max_x &&
                            point.y >= display_focus->min_y && point.y <= display_focus->max_y));
  };
  vtkNew<vtkPoints> points;
  vtkNew<vtkCellArray> vertices;
  vtkNew<vtkUnsignedCharArray> colors;
  colors->SetNumberOfComponents(3);
  colors->SetName("颜色");
  double min_z = std::numeric_limits<double>::infinity();
  double max_z = -std::numeric_limits<double>::infinity();
  size_t eligible = display_focus ? 0 : cloud->size();
  if (color_by_height || display_focus) {
    for (const auto& point : cloud->points) {
      if (!visible(point)) continue;
      if (display_focus) ++eligible;
      min_z = std::min(min_z, static_cast<double>(point.z));
      max_z = std::max(max_z, static_cast<double>(point.z));
    }
  }
  // 先从完整阶段点云筛出当前XY窗口，再限制显示数量；全图保持原有抽样上限。
  const size_t stride = maximum_points == 0 || eligible <= maximum_points ? 1 :
      std::max<size_t>(1, (eligible + maximum_points - 1) / maximum_points);
  size_t selected = 0;
  for (size_t i = 0; i < cloud->size(); i += display_focus ? 1 : stride) {
    const auto& point = cloud->points[i];
    if (!visible(point) || (display_focus && selected++ % stride != 0)) continue;
    const vtkIdType id = points->InsertNextPoint(point.x, point.y, point.z);
    vertices->InsertNextCell(1);
    vertices->InsertCellPoint(id);
    const Rgb point_color = color_by_height && std::isfinite(min_z)
                                ? heightColor(point.z, min_z, max_z)
                                : color;
    colors->InsertNextTypedTuple(point_color.data());
    bounds.add(point.x, point.y, point.z);
    if (shown) ++*shown;
  }
  if (!points->GetNumberOfPoints()) return;

  vtkNew<vtkPolyData> poly;
  poly->SetPoints(points);
  poly->SetVerts(vertices);
  poly->GetPointData()->SetScalars(colors);
  vtkNew<vtkPolyDataMapper> mapper;
  mapper->SetInputData(poly);
  mapper->SetScalarModeToUsePointData();
  vtkNew<vtkActor> actor;
  actor->SetMapper(mapper);
  actor->GetProperty()->SetPointSize(static_cast<float>(point_size));
  actor->GetProperty()->SetOpacity(opacity);
  renderer->AddActor(actor);
}

void addPlanePatches(vtkRenderer* renderer, const std::vector<LocalPlane>* patches,
                     Bounds& bounds) {
  if (!patches) return;
  for (const auto& patch : *patches) {
    if (patch.size <= 0.0) continue;
    const double x0 = patch.x;
    const double x1 = patch.x + patch.size;
    const double y0 = patch.y;
    const double y1 = patch.y + patch.size;
    // 细格只有通过区域生长连续性验收才着面。不能调用 patch.height() 给无效格
    // 回填粗平面，否则会把没有支撑证据的区域误画成连续地面。
    const bool has_surface_grid = patch.surface_resolution > 0.0 &&
        patch.surface_cols > 0 && patch.surface_rows > 0 &&
        patch.local_surfaces.size() == static_cast<size_t>(patch.surface_cols) * patch.surface_rows;
    vtkNew<vtkPoints> surface_points;
    vtkNew<vtkCellArray> surface_quads;
    if (has_surface_grid) {
      for (int row = 0; row < patch.surface_rows; ++row) {
        for (int col = 0; col < patch.surface_cols; ++col) {
          const auto& local = patch.local_surfaces[
              static_cast<size_t>(row) * patch.surface_cols + col];
          if (!local.plane.valid) continue;
          const double cell_x0 = x0 + col * patch.surface_resolution;
          const double cell_x1 = std::min(x1, cell_x0 + patch.surface_resolution);
          const double cell_y0 = y0 + row * patch.surface_resolution;
          const double cell_y1 = std::min(y1, cell_y0 + patch.surface_resolution);
          if (cell_x1 <= cell_x0 || cell_y1 <= cell_y0) continue;
          const std::array<std::array<double, 2>, 4> corners = {{{cell_x0, cell_y0},
              {cell_x1, cell_y0}, {cell_x1, cell_y1}, {cell_x0, cell_y1}}};
          const vtkIdType first = surface_points->GetNumberOfPoints();
          for (const auto& corner : corners) {
            const double z = local.plane.height(corner[0], corner[1]);
            surface_points->InsertNextPoint(corner[0], corner[1], z);
            bounds.add(corner[0], corner[1], z);
          }
          surface_quads->InsertNextCell(4);
          surface_quads->InsertCellPoint(first);
          surface_quads->InsertCellPoint(first + 1);
          surface_quads->InsertCellPoint(first + 2);
          surface_quads->InsertCellPoint(first + 3);
        }
      }
    }
    if (surface_quads->GetNumberOfCells() > 0) {
      vtkNew<vtkPolyData> surface;
      surface->SetPoints(surface_points);
      surface->SetPolys(surface_quads);
      vtkNew<vtkPolyDataMapper> surface_mapper;
      surface_mapper->SetInputData(surface);
      vtkNew<vtkActor> surface_actor;
      surface_actor->SetMapper(surface_mapper);
      surface_actor->GetProperty()->SetColor(0.15, 0.85, 0.82);
      surface_actor->GetProperty()->SetOpacity(0.30);
      surface_actor->GetProperty()->LightingOff();
      renderer->AddActor(surface_actor);
    }

    // 粗块只保留边界，用于标示候选范围；不填面，避免与通过验收的细面混淆。
    if (!patch.plane.valid) continue;
    vtkNew<vtkPoints> border_points;
    vtkNew<vtkCellArray> border_lines;
    const std::array<std::array<double, 2>, 4> corners = {{{x0, y0}, {x1, y0},
                                                             {x1, y1}, {x0, y1}}};
    for (const auto& corner : corners) {
      const double z = patch.plane.height(corner[0], corner[1]) + 0.015;
      border_points->InsertNextPoint(corner[0], corner[1], z);
      bounds.add(corner[0], corner[1], z);
    }
    for (vtkIdType i = 0; i < 4; ++i) {
      border_lines->InsertNextCell(2);
      border_lines->InsertCellPoint(i);
      border_lines->InsertCellPoint((i + 1) % 4);
    }
    vtkNew<vtkPolyData> border;
    border->SetPoints(border_points);
    border->SetLines(border_lines);
    vtkNew<vtkPolyDataMapper> border_mapper;
    border_mapper->SetInputData(border);
    vtkNew<vtkActor> border_actor;
    border_actor->SetMapper(border_mapper);
    border_actor->GetProperty()->SetColor(0.22, 0.58, 0.62);
    border_actor->GetProperty()->SetOpacity(0.72);
    border_actor->GetProperty()->SetLineWidth(1.0);
    border_actor->GetProperty()->LightingOff();
    renderer->AddActor(border_actor);
  }
}

double costmapFallbackHeight(const Costmap& costmap) {
  double fallback_z = 0.0;
  bool have_ground = false;
  for (double z : costmap.ground_z) {
    if (!std::isfinite(z)) continue;
    fallback_z = have_ground ? std::min(fallback_z, z) : z;
    have_ground = true;
  }
  return fallback_z;
}

void addGroundCompletion(vtkRenderer* renderer, const Costmap& costmap, Bounds& bounds) {
  if (costmap.rows <= 0 || costmap.cols <= 0) return;
  std::vector<uint8_t> kinds(costmap.ground_z.size(), 0);
  for (const auto& record : costmap.ground_completions) kinds.at(record.index) = record.kind;
  const std::array<Rgb, 3> palette = {{{63, 186, 125}, {57, 203, 213}, {255, 215, 90}}};
  vtkNew<vtkPoints> points;
  vtkNew<vtkCellArray> quads;
  vtkNew<vtkUnsignedCharArray> colors;
  colors->SetNumberOfComponents(3);
  // 此阶段按原分辨率画格，不能以显示抽样漏掉单格缺口；Z仍是各格实际局部高程。
  for (size_t i = 0; i < costmap.ground_z.size(); ++i) {
    if (!std::isfinite(costmap.ground_z[i])) continue;
    const double x = costmap.origin_x + (i % costmap.cols) * costmap.resolution;
    const double y = costmap.origin_y + (i / costmap.cols) * costmap.resolution;
    const double z = costmap.ground_z[i] + .008;
    const auto& color = palette.at(kinds[i]);
    const vtkIdType first = points->GetNumberOfPoints();
    points->InsertNextPoint(x, y, z);
    points->InsertNextPoint(x + costmap.resolution, y, z);
    points->InsertNextPoint(x + costmap.resolution, y + costmap.resolution, z);
    points->InsertNextPoint(x, y + costmap.resolution, z);
    quads->InsertNextCell(4);
    for (int j = 0; j < 4; ++j) { quads->InsertCellPoint(first + j); colors->InsertNextTypedTuple(color.data()); }
    bounds.add(x, y, z);bounds.add(x + costmap.resolution, y + costmap.resolution, z);
  }
  vtkNew<vtkPolyData> poly;
  poly->SetPoints(points);poly->SetPolys(quads);poly->GetPointData()->SetScalars(colors);
  vtkNew<vtkPolyDataMapper> mapper;mapper->SetInputData(poly);
  vtkNew<vtkActor> actor;actor->SetMapper(mapper);actor->GetProperty()->LightingOff();
  renderer->AddActor(actor);
}

void addCostmap(vtkRenderer* renderer, const Costmap* costmap, Bounds& bounds,
                std::array<size_t, 8>& counts, uint8_t region_mask = 0xff,
                bool use_base_region = false, const Bounds* display_focus = nullptr,
                int embedded_point_size = 0) {
  counts.fill(0);
  if (!costmap || costmap->rows <= 0 || costmap->cols <= 0) return;
  const double fallback_z = costmapFallbackHeight(*costmap);

  const size_t cells = static_cast<size_t>(costmap->rows) * static_cast<size_t>(costmap->cols);
  const int stride = std::max(1, static_cast<int>(std::ceil(std::sqrt(
      static_cast<double>(cells) / static_cast<double>(kMaxMapCells)))));
  // 新地图用实体点表达 1/2/3/7 的实际障碍高度；网格只保留地面、未知和
  // 没有对应点云的诊断层。旧的手工 Costmap 没有 layer_mask 时维持原网格显示。
  const bool layered = hasLayerMask(*costmap);
  const std::array<uint8_t, 8> grid_regions = layered
      ? std::array<uint8_t, 8>{0, 4, 5, 6, 255, 255, 255, 255}
      : std::array<uint8_t, 8>{0, 1, 2, 3, 4, 5, 6, 7};
  for (uint8_t region : grid_regions) {
    if (region > 7U) continue;
    vtkNew<vtkPoints> points;
    vtkNew<vtkCellArray> quads;
    for (int row = 0; row < costmap->rows; row += stride) {
      for (int col = 0; col < costmap->cols; col += stride) {
        const size_t index = static_cast<size_t>(costmap->index(row, col));
        if ((layersAt(*costmap, index, use_base_region) & regionBit(region)) == 0 ||
            !regionVisible(region, region_mask)) continue;
        ++counts[region];
        const bool has_ground_z = index < costmap->ground_z.size() && std::isfinite(costmap->ground_z[index]);
        const double z = valueAt(costmap->ground_z, index, fallback_z) + 0.008;
        const double x0 = costmap->origin_x + col * costmap->resolution;
        const double y0 = costmap->origin_y + row * costmap->resolution;
        const double edge = costmap->resolution * stride;
        const vtkIdType p0 = points->InsertNextPoint(x0, y0, z);
        points->InsertNextPoint(x0 + edge, y0, z);
        points->InsertNextPoint(x0 + edge, y0 + edge, z);
        points->InsertNextPoint(x0, y0 + edge, z);
        quads->InsertNextCell(4);
        quads->InsertCellPoint(p0);
        quads->InsertCellPoint(p0 + 1);
        quads->InsertCellPoint(p0 + 2);
        quads->InsertCellPoint(p0 + 3);
        if (has_ground_z) bounds.add(x0, y0, z);
      }
    }
    if (!points->GetNumberOfPoints()) continue;
    vtkNew<vtkPolyData> poly;
    poly->SetPoints(points);
    poly->SetPolys(quads);
    vtkNew<vtkPolyDataMapper> mapper;
    mapper->SetInputData(poly);
    vtkNew<vtkActor> actor;
    actor->SetMapper(mapper);
    const Rgb color = regionColor(region);
    actor->GetProperty()->SetColor(color[0] / 255.0, color[1] / 255.0, color[2] / 255.0);
    actor->GetProperty()->LightingOff();
    actor->GetProperty()->SetOpacity(region == 5U ? .58 : 1.0);
    renderer->AddActor(actor);
  }

  if (!layered) return;
  const auto add_height_layer = [&](uint8_t region, const CloudPtr& cloud, const Rgb& color) {
    if (!regionVisible(region, region_mask)) return;
    size_t point_count = 0;
    const int point_size = embedded_point_size == 0
        ? (region == 7U ? 4 : 5) : embedded_point_size;
    addCloud(renderer, cloud, color, .98, point_size, bounds, &point_count, false, display_focus);
    counts[region] += point_count;
  };
  // 点云均为原始地图绝对 XYZ，因而同一 XY 的低障、车体高度障碍、高空点和
  // 高度待定实体能在三维视图同时出现，不能再由 region/base_region 的单一摘要互相覆盖。
  add_height_layer(1, costmap->body_points, regionColor(1));
  add_height_layer(2, costmap->low_points, regionColor(2));
  add_height_layer(3, costmap->high_points, regionColor(3));
  // 归一后的零散地面点保留实测XYZ，随地面图层显隐，不重新投影高度。
  if (regionVisible(0, region_mask)) {
    const int point_size = embedded_point_size == 0 ? 4 : embedded_point_size;
    addCloud(renderer, costmap->normalized_ground_points, regionColor(0), .98, point_size,
             bounds, nullptr, false, display_focus);
  }
  // 第 7 位表示实际观测到、但无法可靠估算相对高度的实体，不能与空未知格混淆。
  add_height_layer(7, costmap->unclassified_points, regionColor(7));
}

void addTopCostmapImage(vtkRenderer* renderer, const Costmap& costmap, Bounds& bounds,
                        std::array<size_t, 8>& counts, uint8_t region_mask) {
  counts.fill(0);
  if (costmap.rows <= 0 || costmap.cols <= 0) return;
  vtkNew<vtkImageData> image;
  image->SetDimensions(costmap.cols, costmap.rows, 1);
  image->SetExtent(0, costmap.cols - 1, 0, costmap.rows - 1, 0, 0);
  image->SetSpacing(costmap.resolution, costmap.resolution, 1.0);
  const double flat_z = costmapFallbackHeight(costmap) - 0.02;
  image->SetOrigin(costmap.origin_x + costmap.resolution * .5,
                   costmap.origin_y + costmap.resolution * .5, flat_z);
  image->AllocateScalars(VTK_UNSIGNED_CHAR, 4);
  for (int row = 0; row < costmap.rows; ++row) {
    for (int col = 0; col < costmap.cols; ++col) {
      const size_t index = static_cast<size_t>(costmap.index(row, col));
      const uint8_t region = visibleRegionAt(costmap, index, region_mask, true);
      auto* pixel = static_cast<unsigned char*>(image->GetScalarPointer(col, row, 0));
      if (region > 7U) {
        pixel[0] = pixel[1] = pixel[2] = pixel[3] = 0;
        continue;
      }
      const Rgb color = regionColor(region);
      pixel[0] = color[0];
      pixel[1] = color[1];
      pixel[2] = color[2];
      pixel[3] = 255;
      ++counts[region];
    }
  }
  vtkNew<vtkImageActor> actor;
  actor->SetInputData(image);
  actor->InterpolateOff();
  renderer->AddActor(actor);
  bounds.add(costmap.origin_x, costmap.origin_y, flat_z);
  bounds.add(costmap.origin_x + costmap.cols * costmap.resolution,
             costmap.origin_y + costmap.rows * costmap.resolution, flat_z);
}

void addPath(vtkRenderer* renderer, const std::vector<PathPoint>* path, Bounds& bounds) {
  if (!path || path->empty()) return;
  vtkNew<vtkPoints> points;
  vtkNew<vtkCellArray> lines;
  for (const auto& pose : *path) {
    if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.z)) continue;
    points->InsertNextPoint(pose.x, pose.y, pose.z + 0.045);
    bounds.add(pose.x, pose.y, pose.z);
  }
  const vtkIdType n = points->GetNumberOfPoints();
  if (n < 1) return;
  if (n >= 2) {
    lines->InsertNextCell(n);
    for (vtkIdType id = 0; id < n; ++id) lines->InsertCellPoint(id);
  }
  vtkNew<vtkPolyData> poly;
  poly->SetPoints(points);
  poly->SetLines(lines);
  vtkNew<vtkPolyDataMapper> mapper;
  mapper->SetInputData(poly);
  vtkNew<vtkActor> actor;
  actor->SetMapper(mapper);
  actor->GetProperty()->SetColor(0.10, 0.95, 1.0);
  actor->GetProperty()->SetLineWidth(4.0);
  renderer->AddActor(actor);

  vtkNew<vtkPoints> endpoint_points;
  vtkNew<vtkCellArray> vertices;
  endpoint_points->InsertNextPoint(points->GetPoint(0));
  vertices->InsertNextCell(1);
  vertices->InsertCellPoint(0);
  if (n > 1) {
    endpoint_points->InsertNextPoint(points->GetPoint(n - 1));
    vertices->InsertNextCell(1);
    vertices->InsertCellPoint(1);
  }
  vtkNew<vtkUnsignedCharArray> colors;
  colors->SetNumberOfComponents(3);
  const Rgb start = {40, 235, 100};
  const Rgb goal = {245, 80, 210};
  colors->InsertNextTypedTuple(start.data());
  if (n > 1) colors->InsertNextTypedTuple(goal.data());
  vtkNew<vtkPolyData> endpoints;
  endpoints->SetPoints(endpoint_points);
  endpoints->SetVerts(vertices);
  endpoints->GetPointData()->SetScalars(colors);
  vtkNew<vtkPolyDataMapper> endpoint_mapper;
  endpoint_mapper->SetInputData(endpoints);
  endpoint_mapper->SetScalarModeToUsePointData();
  vtkNew<vtkActor> endpoint_actor;
  endpoint_actor->SetMapper(endpoint_mapper);
  endpoint_actor->GetProperty()->SetPointSize(12.0);
  renderer->AddActor(endpoint_actor);
}

void appendBox(vtkPoints* points, vtkCellArray* faces, double x, double y, double yaw,
               double length, double width, double z0, double z1) {
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  const std::array<std::array<double, 2>, 4> local = {{{-length * .5, -width * .5},
                                                          {length * .5, -width * .5},
                                                          {length * .5, width * .5},
                                                          {-length * .5, width * .5}}};
  const vtkIdType base = points->GetNumberOfPoints();
  for (double z : {z0, z1}) {
    for (const auto& corner : local) {
      points->InsertNextPoint(x + c * corner[0] - s * corner[1],
                              y + s * corner[0] + c * corner[1], z);
    }
  }
  constexpr std::array<std::array<vtkIdType, 4>, 6> kFaces = {{{0, 1, 2, 3}, {4, 7, 6, 5},
                                                                  {0, 4, 5, 1}, {1, 5, 6, 2},
                                                                  {2, 6, 7, 3}, {3, 7, 4, 0}}};
  for (const auto& face : kFaces) {
    faces->InsertNextCell(4);
    for (vtkIdType point : face) faces->InsertCellPoint(base + point);
  }
}

void addVehicle(vtkRenderer* renderer, const std::vector<PathPoint>* path,
                const Vehicle* vehicle, const Costmap* costmap, Bounds& bounds) {
  if (!path || path->empty() || !vehicle) return;
  vtkNew<vtkPoints> body_points;
  vtkNew<vtkCellArray> body_faces;
  vtkNew<vtkPoints> headroom_points;
  vtkNew<vtkCellArray> headroom_faces;
  const size_t stride = std::max<size_t>(1, path->size() / 12);
  auto add_pose = [&](const PathPoint& pose) {
    double ground = pose.z;
    if (!std::isfinite(ground) && costmap) ground = costmap->groundAt(pose.x, pose.y);
    if (!std::isfinite(ground)) return;
    appendBox(body_points, body_faces, pose.x, pose.y, pose.yaw, vehicle->length, vehicle->width,
              ground, ground + vehicle->height);
    appendBox(headroom_points, headroom_faces, pose.x, pose.y, pose.yaw, vehicle->length,
              vehicle->width, ground + vehicle->height, ground + vehicle->lethalHeight());
    bounds.add(pose.x, pose.y, ground + vehicle->lethalHeight());
  };
  for (size_t i = 0; i < path->size(); i += stride) add_pose((*path)[i]);
  if ((path->size() - 1) % stride != 0) add_pose(path->back());

  auto add_box_actor = [renderer](vtkPoints* points, vtkCellArray* faces, const double color[3],
                                  double opacity) {
    if (!points->GetNumberOfPoints()) return;
    vtkNew<vtkPolyData> poly;
    poly->SetPoints(points);
    poly->SetPolys(faces);
    vtkNew<vtkPolyDataMapper> mapper;
    mapper->SetInputData(poly);
    vtkNew<vtkActor> actor;
    actor->SetMapper(mapper);
    actor->GetProperty()->SetColor(color[0], color[1], color[2]);
    actor->GetProperty()->SetOpacity(opacity);
    actor->GetProperty()->SetEdgeVisibility(true);
    actor->GetProperty()->SetEdgeColor(color[0], color[1], color[2]);
    actor->GetProperty()->SetLineWidth(2.0);
    renderer->AddActor(actor);
  };
  const double body_color[] = {0.30, 0.72, 1.00};
  const double headroom_color[] = {1.00, 0.88, 0.20};
  add_box_actor(body_points, body_faces, body_color, 0.46);
  add_box_actor(headroom_points, headroom_faces, headroom_color, 0.22);
}

void useChineseFont(vtkTextProperty* property) {
  const std::filesystem::path font = "C:/Windows/Fonts/msyh.ttc";
  if (std::filesystem::exists(font)) {
    property->SetFontFamily(VTK_FONT_FILE);
    property->SetFontFile(font.string().c_str());
  } else {
    property->SetFontFamilyToArial();
  }
}

void addOverlay(vtkRenderer* renderer, const VtkScene& scene, const std::array<size_t, 8>& counts,
                size_t cloud_points, size_t highlight_points, size_t rejected_points,
                int window_height = 820) {
  std::ostringstream legend;
  legend << "图例\n";
  if (scene.ground_completion) {
    legend << "绿=原地面支撑，青=真实近地点回收，黄=内部缺口推断\n"
           << "原始点云未改写；补全净空为推断来源，地面支撑不等同整车可通行\n";
  } else {
    if (scene.cloud && scene.rejected) {
      legend << "青蓝: 去噪保留点  红: 去噪剔除点\n";
    } else {
      legend << "彩色: 当前阶段点云  绿: 地面/内点  红: 剔除/外点\n";
    }
    legend << "代价图实体: 红=致命障碍  橙=低障（优先避让；无可行避障路线且整车净空通过时条件通行）  紫=高空  亮灰=待定高度占据（不可通行）\n"
           << "亮青面: 连续验收局部地面  暗青细框: 粗候选范围  青线: 三维路径\n"
           << "坐标轴: 红=X  绿=Y  蓝=Z\n"
           << "代价图底图格/实体点: ";
    for (uint8_t region = 0; region <= 7; ++region) {
      if (region) legend << "  ";
      legend << regionName(region) << '=' << counts[region];
    }
    legend << "\n显示采样: 点云=" << cloud_points << "，地面=" << highlight_points
           << "，剔除=" << rejected_points;
    if (scene.costmap && scene.costmap->rows > 0) {
      legend << "\n代价图网格=" << scene.costmap->cols << 'x' << scene.costmap->rows
             << "，未知无高程使用场景基准高度显示";
    }
  }

  vtkNew<vtkTextActor> legend_actor;
  legend_actor->SetInput(legend.str().c_str());
  legend_actor->SetDisplayPosition(16, 16);
  auto* legend_property = legend_actor->GetTextProperty();
  useChineseFont(legend_property);
  legend_property->SetFontSize(18);
  legend_property->SetColor(0.94, 0.96, 1.0);
  legend_property->SetBackgroundColor(0.03, 0.04, 0.07);
  legend_property->SetBackgroundOpacity(0.72);
  renderer->AddActor2D(legend_actor);

  std::ostringstream height;
  height << std::fixed << std::setprecision(2);
  if (scene.vehicle) {
    height << "车辆: " << scene.vehicle->length << " x " << scene.vehicle->width
           << " m  |  车高: " << scene.vehicle->height << " m  |  头碰余量: "
           << scene.vehicle->headroom << " m";
    if (scene.path && !scene.path->empty()) {
      const auto& pose = scene.path->front();
      double ground = pose.z;
      if (!std::isfinite(ground) && scene.costmap) ground = scene.costmap->groundAt(pose.x, pose.y);
      if (std::isfinite(ground)) {
        height << "\n路径起点: g=" << ground << " m  |  车顶="
               << ground + scene.vehicle->height << " m，净空上界="
               << ground + scene.vehicle->lethalHeight() << " m";
      }
    }
  } else {
    height << "高度说明: 平面、地图格与路径均使用地图坐标 Z";
  }
  if (scene.path && !scene.path->empty()) {
    double min_z = std::numeric_limits<double>::infinity();
    double max_z = -std::numeric_limits<double>::infinity();
    for (const auto& point : *scene.path) {
      if (!std::isfinite(point.z)) continue;
      min_z = std::min(min_z, point.z);
      max_z = std::max(max_z, point.z);
    }
    if (std::isfinite(min_z)) height << "\n路径地面高程: " << min_z << "~" << max_z << " m";
  }
  vtkNew<vtkTextActor> height_actor;
  height_actor->SetInput(height.str().c_str());
  height_actor->SetDisplayPosition(16, std::max(16, window_height - 102));
  auto* height_property = height_actor->GetTextProperty();
  useChineseFont(height_property);
  height_property->SetFontSize(16);
  height_property->SetColor(1.0, 0.92, 0.40);
  height_property->SetBackgroundColor(0.03, 0.04, 0.07);
  height_property->SetBackgroundOpacity(0.72);
  renderer->AddActor2D(height_actor);
}

void addTitle(vtkRenderer* renderer, const std::string& title, int window_height) {
  vtkNew<vtkTextActor> title_actor;
  title_actor->SetInput(title.c_str());
  title_actor->SetDisplayPosition(16, std::max(16, window_height - 32));
  useChineseFont(title_actor->GetTextProperty());
  title_actor->GetTextProperty()->SetFontSize(16);
  title_actor->GetTextProperty()->SetColor(0.95, 0.97, 1.0);
  renderer->AddActor2D(title_actor);
}

void setCamera(vtkRenderer* renderer, const Bounds& bounds, bool top_view) {
  renderer->ResetCamera();
  if (!bounds.valid()) return;
  // 标题和高度说明在上方、图例在下方；相机额外后退以保留覆盖文字区域。
  constexpr double kOverlayCameraPadding = 1.85;
  auto* camera = renderer->GetActiveCamera();
  const double cx = (bounds.min_x + bounds.max_x) * 0.5;
  const double cy = (bounds.min_y + bounds.max_y) * 0.5;
  const double cz = (bounds.min_z + bounds.max_z) * 0.5;
  const double span = bounds.span();
  if (top_view) {
    camera->SetParallelProjection(true);
    camera->SetFocalPoint(cx, cy, cz);
    camera->SetPosition(cx, cy, bounds.max_z + span * 2.0);
    camera->SetViewUp(0.0, 1.0, 0.0);
    camera->SetParallelScale(span * 0.58 * kOverlayCameraPadding);
  } else {
    camera->SetParallelProjection(false);
    camera->SetFocalPoint(cx, cy, cz);
    camera->SetPosition(cx + span * 1.15 * kOverlayCameraPadding,
                        cy - span * 1.35 * kOverlayCameraPadding,
                        cz + span * 0.95 * kOverlayCameraPadding);
    camera->SetViewUp(0.0, 0.0, 1.0);
  }
  renderer->ResetCameraClippingRange();
}

void savePng(vtkRenderWindow* window, const std::string& screenshot) {
  if (screenshot.empty()) return;
  const std::filesystem::path path = std::filesystem::u8path(screenshot);
  std::error_code error;
  if (!path.parent_path().empty()) std::filesystem::create_directories(path.parent_path(), error);
  if (error) {
    throw std::runtime_error("无法创建截图目录: " + error.message());
  }
  std::filesystem::remove(path, error);
  if (error) {
    throw std::runtime_error("无法覆盖截图文件: " + error.message());
  }
  vtkNew<vtkWindowToImageFilter> capture;
  capture->SetInput(window);
  // 背景已在 VTK 中合成；输出 RGB 避免帧缓冲 alpha 使浏览器中的地图透明。
  capture->SetInputBufferTypeToRGB();
  capture->ReadFrontBufferOff();
  capture->Update();
  vtkNew<vtkPNGWriter> writer;
  writer->SetFileName(path.string().c_str());
  writer->SetInputConnection(capture->GetOutputPort());
  writer->Write();
  if (!std::filesystem::exists(path) || std::filesystem::file_size(path, error) == 0 || error) {
    throw std::runtime_error("PNG截图写入失败: " + path.u8string());
  }
}

void saveStageDescription(const std::string& frame_path, const std::string& description) {
  const std::filesystem::path export_dir = std::filesystem::u8path(frame_path).parent_path();
  std::error_code error;
  if (!export_dir.empty()) std::filesystem::create_directories(export_dir, error);
  if (error) throw std::runtime_error("无法创建VTK阶段说明目录");
  const auto description_path = export_dir / std::filesystem::u8path("vtk_stage.txt");
  std::ofstream output(description_path, std::ios::binary | std::ios::trunc);
  if (!output) throw std::runtime_error("无法写入VTK阶段说明");
  output.write(description.data(), static_cast<std::streamsize>(description.size()));
  output.put('\n');
  if (!output) throw std::runtime_error("VTK阶段说明写入失败");
}

enum class EmbeddedStage { Raw, Filtered, Rejected, Voxel, Patches, Terrain, Segmentation, Relative, Ground, Obstacles, Costmap, Top, GroundCompletion, PostNoise, PostNoiseRejected, NormalizedGround, RemovedGhost };

struct EmbeddedState {
  EmbeddedStage stage = EmbeddedStage::Costmap;
  uint8_t region_mask = 0xff;
  uint8_t overlay_mask = 27;
  int width = 1280;
  int height = 820;
  int point_size = 1;
  std::string route_status = "路径状态：尚未规划";
  std::string stage_description;
  Bounds focus; // 仅限制显示点云的XY窗口；从不裁切参与计算或导出的原始数据。
};

std::string lowObstacleRouteStatus(const PlanResult& plan) {
  std::string status;
  if (plan.low_obstacle_used) {
    status = "路径状态：已条件通行低障；低障优先避让阶段未完成路线";
  } else if (plan.low_obstacle_relaxed && !plan.path.empty()) {
    status = "路径状态：条件通行复核成功，最终路线未经过低障";
  } else if (plan.low_obstacle_relaxed) {
    status = "路径状态：低障优先避让与条件通行阶段均未找到路线";
  } else if (!plan.path.empty()) {
    status = "路径状态：路线已优先避开低障";
  } else if (plan.success) {
    status = "路径状态：尚未请求路径";
  } else {
    status = "路径状态：未生成路线";
  }
  if (!plan.preference_message.empty()) status += "；" + plan.preference_message;
  return status;
}

const char* embeddedStageName(EmbeddedStage stage) {
  switch (stage) {
    case EmbeddedStage::Raw: return "原始点云";
    case EmbeddedStage::Filtered: return "去噪后保留点与剔除点";
    case EmbeddedStage::Rejected: return "被去噪剔除点与疑似残影";
    case EmbeddedStage::Voxel: return "体素降采样";
    case EmbeddedStage::Patches: return "粗候选与连续局部地面";
    case EmbeddedStage::Terrain: return "适配后的地面模型与观测支撑";
    case EmbeddedStage::Segmentation: return "地面与非地面分离（去噪前）";
    case EmbeddedStage::PostNoise: return "非地面二次去噪对照";
    case EmbeddedStage::PostNoiseRejected: return "非地面二次去噪剔除点";
    case EmbeddedStage::NormalizedGround: return "地面审核：近地点归一";
    case EmbeddedStage::RemovedGhost: return "地面审核：疑似残影剔除";
    case EmbeddedStage::Relative: return "非地面相对高度";
    case EmbeddedStage::Ground: return "地面点";
    case EmbeddedStage::Obstacles: return "非地面点";
    case EmbeddedStage::Costmap: return "三维代价地图";
    case EmbeddedStage::Top: return "代价地图俯视";
    case EmbeddedStage::GroundCompletion: return "地面补全来源验证";
  }
  return "未知阶段";
}

bool parseEmbeddedStage(const std::string& text, EmbeddedStage& stage) {
  static const std::array<std::pair<const char*, EmbeddedStage>, 17> kStages = {{{"raw", EmbeddedStage::Raw},
      {"filtered", EmbeddedStage::Filtered}, {"rejected", EmbeddedStage::Rejected},
      {"voxel", EmbeddedStage::Voxel}, {"patches", EmbeddedStage::Patches},
      {"terrain", EmbeddedStage::Terrain},
      {"segmentation", EmbeddedStage::Segmentation}, {"relative", EmbeddedStage::Relative},
      {"post_noise", EmbeddedStage::PostNoise}, {"post_noise_rejected", EmbeddedStage::PostNoiseRejected},
      {"normalized_ground", EmbeddedStage::NormalizedGround}, {"removed_ghost", EmbeddedStage::RemovedGhost},
      {"ground", EmbeddedStage::Ground}, {"obstacles", EmbeddedStage::Obstacles},
      {"costmap", EmbeddedStage::Costmap}, {"top", EmbeddedStage::Top}, {"ground_completion", EmbeddedStage::GroundCompletion}}};
  for (const auto& item : kStages) {
    if (text == item.first) {
      stage = item.second;
      return true;
    }
  }
  return false;
}

bool parseEmbeddedInteger(const std::string& text, int minimum, int maximum, int& value) {
  try {
    size_t consumed = 0;
    const long long parsed = std::stoll(text, &consumed, 10);
    if (consumed != text.size() || parsed < minimum || parsed > maximum) return false;
    value = static_cast<int>(parsed);
    return true;
  } catch (const std::exception&) {
    return false;
  }
}

bool parseEmbeddedNumber(const std::string& text, double minimum, double maximum, double& value) {
  try {
    size_t consumed = 0;
    const double parsed = std::stod(text, &consumed);
    if (consumed != text.size() || !std::isfinite(parsed) || parsed < minimum || parsed > maximum) return false;
    value = parsed;
    return true;
  } catch (const std::exception&) {
    return false;
  }
}

void embeddedError(const std::string& message) {
  std::cout << "@@VTK_ERROR " << message << '\n' << std::flush;
}

bool isTopStage(EmbeddedStage stage) { return stage == EmbeddedStage::Top || stage == EmbeddedStage::GroundCompletion; }
bool isCostmapStage(EmbeddedStage stage) {
  return stage == EmbeddedStage::Costmap || stage == EmbeddedStage::Top;
}

void setEmbeddedCamera(vtkRenderer* renderer, const Bounds& bounds, bool top_view) {
  if (!bounds.valid()) return;
  auto* camera = renderer->GetActiveCamera();
  const double cx = (bounds.min_x + bounds.max_x) * .5;
  const double cy = (bounds.min_y + bounds.max_y) * .5;
  const double cz = (bounds.min_z + bounds.max_z) * .5;
  if (top_view) {
    camera->SetParallelProjection(true);
    camera->SetFocalPoint(cx, cy, cz);
    camera->SetPosition(cx, cy, cz + 1.0);
    camera->SetViewUp(0.0, 1.0, 0.0);
  } else {
    camera->SetParallelProjection(false);
    camera->SetFocalPoint(cx, cy, cz);
    camera->SetPosition(cx + 1.15, cy - 1.35, cz + .95);
    camera->SetViewUp(0.0, 0.0, 1.0);
  }
  const double minimum_depth = std::max(1e-3, bounds.span() * 1e-3);
  const auto padded = [minimum_depth](double minimum, double maximum) {
    const double span = std::max(maximum - minimum, minimum_depth);
    const double padding = span * .10;
    return std::array<double, 2>{minimum - padding, maximum + padding};
  };
  const auto x = padded(bounds.min_x, bounds.max_x);
  const auto y = padded(bounds.min_y, bounds.max_y);
  const auto z = padded(bounds.min_z, bounds.max_z);
  const double view_bounds[6] = {x[0], x[1], y[0], y[1], z[0], z[1]};
  renderer->ResetCamera(view_bounds);
  renderer->ResetCameraClippingRange(view_bounds);
}

bool focusEmbeddedCamera(vtkRenderer* renderer, const Bounds& bounds,
                         double x, double y, double world_height) {
  if (!bounds.valid()) return false;
  auto* camera = renderer->GetActiveCamera();
  const double z = (bounds.min_z + bounds.max_z) * .5;
  // 正交相机仍需置于数据范围外，才能让 VTK 依据完整范围建立有效裁剪面。
  const double distance = std::max({bounds.span() * 2.0, world_height, 1.0});
  camera->SetParallelProjection(true);
  camera->SetFocalPoint(x, y, z);
  camera->SetPosition(x, y, z + distance);
  camera->SetViewUp(0.0, 1.0, 0.0);
  camera->SetParallelScale(world_height * .5);
  renderer->ResetCameraClippingRange();
  return true;
}

std::string embeddedOverlayDescription(const std::string& title, EmbeddedStage stage,
                                       const GroundResult& ground, const Costmap& costmap,
                                       const std::vector<PathPoint>& path, const Vehicle& vehicle,
                                       bool relative_z, bool model_overlay,
                                       const std::string& route_status) {
  std::ostringstream text;
  text << title << " | " << embeddedStageName(stage);
  if (relative_z) {
    text << "\n本阶段 Z 为相对局部地面高度，不叠加原坐标平面、路径或车辆";
  } else {
    if (isCostmapStage(stage)) {
      text << "\n红=致命实体，橙=低障（优先避让；无可行避障路线且整车净空通过时条件通行），紫=高空实体，亮灰=待定高度占据（不可通行）";
      text << "\n" << route_status;
    }
    if (stage == EmbeddedStage::Filtered) {
      text << "\n青蓝=去噪保留点，红=去噪剔除点";
    }
    if (stage == EmbeddedStage::Rejected) {
      text << "\n红=孤立噪声，橙=代价地图剔除的疑似残影（保留原始坐标）";
    }
    if (stage == EmbeddedStage::Patches) {
      if (ground.backend_id == "local") {
        text << "\n亮青面=连续局部地面，暗青框=粗候选范围；无亮面处未生成局部面";
      } else {
        text << "\n当前为 " << ground.backend_label
             << " 适配后的模型/候选，不按 RANSAC 平面解释；绿点才是原始地面观测";
      }
    }
    if (stage == EmbeddedStage::PostNoise || stage == EmbeddedStage::PostNoiseRejected) {
      text << (stage == EmbeddedStage::PostNoise
          ? "\n青蓝=非地面保留点，红=二次去噪剔除点"
          : "\n暗绿=原地面背景，红=二次去噪剔除点");
      text << "；邻域只含非地面，地面不参与计数";
      text << "\n全图：去噪前 " << ground.obstacles_before_noise->size()
           << "，保留 " << ground.obstacles->size() << "，剔除 " << ground.post_noise_rejected->size();
    }
    if (stage == EmbeddedStage::NormalizedGround || stage == EmbeddedStage::RemovedGhost) {
      text << (stage == EmbeddedStage::NormalizedGround
          ? "\n暗绿=原地面，青=归一观测；亮灰=保留的待定观测"
          : "\n暗绿=原地面，橙=被移除残影；亮灰=保留的待定观测");
      text << "\n全图：归一 " << costmap.normalized_ground_points->size()
           << " 点，残影 " << costmap.removed_ghost_points->size()
           << " 点；参数与拒绝原因见建图流程第4阶段和阶段统计";
    }
    if (stage == EmbeddedStage::Terrain) {
      if (ground.backend_id == "local") {
        text << "\n亮青面=自实现连续局部地面，原始点与高程均为地图绝对坐标";
      } else {
        text << "\n按高程着色=适配后的上游模型；可叠加绿色原始地面点，模型存在不代表有观测或可通行";
      }
    }
    if (model_overlay && ground.backend_id != "local" &&
        stage != EmbeddedStage::Patches && stage != EmbeddedStage::Terrain) {
      text << "\n按高程着色=适配后的地面模型，仅用于高度来源核查，不代表自由或可通行地面";
    }
    if (stage == EmbeddedStage::GroundCompletion) {
      const auto recovered = std::count_if(costmap.ground_completions.begin(), costmap.ground_completions.end(),
          [](const GroundCompletion& record) { return record.kind == 1; });
      text << "\n全图统计：绿=原地面，青=真实点回收 " << recovered << " 格，黄=缺口推断 "
           << costmap.ground_completions.size() - static_cast<size_t>(recovered)
           << " 格；净空推断独立标记，原始点云不变";
    }
    if (!path.empty()) {
      double ground = path.front().z;
      if (!std::isfinite(ground)) ground = costmap.groundAt(path.front().x, path.front().y);
      if (std::isfinite(ground)) {
        text << "\n车辆 " << std::fixed << std::setprecision(2) << vehicle.length << 'x' << vehicle.width
             << "m，g=" << ground << "m，车顶=" << ground + vehicle.height
             << "m，净空上界=" << ground + vehicle.lethalHeight() << "m";
      }
    }
  }
  return text.str();
}

void addEmbeddedOverlay(vtkRenderer* renderer, EmbeddedStage stage, int height) {
  const std::string title = embeddedStageName(stage);
  vtkNew<vtkTextActor> actor;
  actor->SetInput(title.c_str());
  actor->SetDisplayPosition(12, std::max(12, height - 50));
  useChineseFont(actor->GetTextProperty());
  actor->GetTextProperty()->SetFontSize(14);
  actor->GetTextProperty()->SetColor(0.95, 0.97, 1.0);
  actor->GetTextProperty()->SetBackgroundColor(0.03, 0.04, 0.07);
  actor->GetTextProperty()->SetBackgroundOpacity(.72);
  renderer->AddActor2D(actor);
}

Bounds buildEmbeddedScene(vtkRenderer* renderer, EmbeddedState& state,
                          const DebugStages& stages, const GroundResult& ground,
                          const Costmap& costmap, const std::vector<PathPoint>& path,
                          const Vehicle& vehicle, const std::string& title, bool reset_camera) {
  renderer->RemoveAllViewProps();
  Bounds bounds;
  std::array<size_t, 8> counts{};
  size_t cloud_points = 0;
  size_t highlight_points = 0;
  size_t rejected_points = 0;
  const bool costmap_stage = isCostmapStage(state.stage);
  const bool top_view = isTopStage(state.stage);
  const bool relative_stage = state.stage == EmbeddedStage::Relative;
  const bool terrain_stage = state.stage == EmbeddedStage::Terrain;
  const bool show_patches = (state.overlay_mask & 4U) != 0;
  const bool show_path = (state.overlay_mask & 8U) != 0;
  const bool show_vehicle = (state.overlay_mask & 16U) != 0;
  Bounds focus = state.focus;
  if (focus.valid()) {
    const double center_x = (focus.min_x + focus.max_x) * .5;
    const double half_width = (focus.max_y - focus.min_y) * .5 * state.width / state.height;
    focus.min_x = center_x - half_width;focus.max_x = center_x + half_width;
  }
  const Bounds* display_focus = focus.valid() ? &focus : nullptr;

  if (costmap_stage) {
    if ((state.overlay_mask & 32U) != 0) {
      addCloud(renderer, stages.raw, {105, 145, 170}, .30, state.point_size, bounds, &cloud_points, true, display_focus);
    }
    if (top_view) {
      addTopCostmapImage(renderer, costmap, bounds, counts, state.region_mask);
    } else {
      addCostmap(renderer, &costmap, bounds, counts, state.region_mask, true, display_focus,
                 state.point_size);
    }
  } else {
    switch (state.stage) {
      case EmbeddedStage::Raw:
        addCloud(renderer, stages.raw, {105, 145, 170}, .72, state.point_size, bounds, &cloud_points, true, display_focus);
        break;
      case EmbeddedStage::Filtered:
        addCloud(renderer, stages.filtered, {70, 185, 230}, .88, state.point_size, bounds, &cloud_points, false, display_focus);
        addCloud(renderer, stages.rejected, {238, 76, 66}, .95, state.point_size, bounds, &rejected_points, false, display_focus);
        break;
      case EmbeddedStage::Rejected:
        addCloud(renderer, stages.rejected, {238, 76, 66}, .95, state.point_size, bounds, &rejected_points, false, display_focus);
        // 代价地图剔除的疑似残影保留原始XYZ，便于在主窗口复查。
        {
          size_t ghost_points = 0;
          addCloud(renderer, costmap.removed_ghost_points, {245, 175, 60}, .95, state.point_size, bounds, &ghost_points, false, display_focus);
          rejected_points += ghost_points;
        }
        break;
      case EmbeddedStage::Voxel:
        addCloud(renderer, stages.voxel, {105, 145, 170}, .78, state.point_size, bounds, &cloud_points, true, display_focus);
        break;
      case EmbeddedStage::Patches:
        if (ground.backend_id == "local") {
          addCloud(renderer, stages.candidates, {105, 145, 170}, .65, state.point_size, bounds, &cloud_points, true, display_focus);
        } else {
          addCloud(renderer, ground.model_points, {105, 145, 210}, .78, state.point_size, bounds, &cloud_points, true, display_focus);
          if ((state.overlay_mask & 1U) != 0) {
            addCloud(renderer, stages.ground, {52, 228, 105}, .96, state.point_size, bounds, &highlight_points, false, display_focus);
          }
        }
        break;
      case EmbeddedStage::Terrain:
        if (ground.backend_id == "local") {
          addCloud(renderer, stages.candidates, {105, 145, 170}, .60, state.point_size, bounds, &cloud_points, true, display_focus);
        } else {
          addCloud(renderer, ground.model_points, {105, 145, 210}, .78, state.point_size, bounds, &cloud_points, true, display_focus);
          if ((state.overlay_mask & 1U) != 0) {
            addCloud(renderer, stages.ground, {52, 228, 105}, .96, state.point_size, bounds, &highlight_points, false, display_focus);
          }
        }
        break;
      case EmbeddedStage::Segmentation:
        if ((state.overlay_mask & 1U) != 0) {
          addCloud(renderer, stages.ground, {52, 228, 105}, .95, state.point_size, bounds, &highlight_points, false, display_focus);
        }
        if ((state.overlay_mask & 2U) != 0) {
          addCloud(renderer, stages.obstacles_before_noise ? stages.obstacles_before_noise : stages.obstacles, {238, 76, 66}, .92, state.point_size, bounds, &rejected_points, false, display_focus);
        }
        break;
      case EmbeddedStage::Relative:
        addCloud(renderer, stages.relative, {105, 145, 170}, .84, state.point_size, bounds, &cloud_points, true, display_focus);
        break;
      case EmbeddedStage::Ground:
        addCloud(renderer, stages.ground, {52, 228, 105}, .95, state.point_size, bounds, &highlight_points, false, display_focus);
        break;
      case EmbeddedStage::Obstacles:
        addCloud(renderer, stages.obstacles, {238, 76, 66}, .92, state.point_size, bounds, &rejected_points, false, display_focus);
        break;
      case EmbeddedStage::PostNoise:
        addCloud(renderer, stages.obstacles, {70, 185, 230}, .85, state.point_size, bounds, &cloud_points, false, display_focus);
        addCloud(renderer, stages.post_noise_rejected, {238, 76, 66}, .98, state.point_size, bounds, &rejected_points, false, display_focus);
        break;
      case EmbeddedStage::PostNoiseRejected:
        addCloud(renderer, stages.ground, {45, 105, 65}, .25, state.point_size, bounds, &cloud_points, false, display_focus);
        addCloud(renderer, stages.post_noise_rejected, {238, 76, 66}, .98, state.point_size, bounds, &rejected_points, false, display_focus);
        break;
      case EmbeddedStage::NormalizedGround:
      case EmbeddedStage::RemovedGhost:
        addCloud(renderer, stages.ground, {45, 105, 65}, .3, state.point_size, bounds, &cloud_points, false, display_focus);
        addCloud(renderer, costmap.unclassified_points, {188, 198, 212}, .7, state.point_size, bounds, &rejected_points, false, display_focus);
        if (state.stage == EmbeddedStage::NormalizedGround) {
          addCloud(renderer, costmap.normalized_ground_points, {57, 203, 213}, 1, state.point_size, bounds, &highlight_points, false, display_focus);
        } else {
          addCloud(renderer, costmap.removed_ghost_points, {245, 175, 60}, 1, state.point_size, bounds, &highlight_points, false, display_focus);
        }
        break;
      case EmbeddedStage::GroundCompletion:
        addGroundCompletion(renderer, costmap, bounds);
        break;
      case EmbeddedStage::Costmap:
      case EmbeddedStage::Top:
        break;
    }
  }
  if (!relative_stage) {
    if (ground.backend_id == "local" && (show_patches || terrain_stage)) {
      addPlanePatches(renderer, &ground.patches, bounds);
    } else if (ground.backend_id != "local" && show_patches &&
               state.stage != EmbeddedStage::Patches && !terrain_stage) {
      // 原生模型阶段已由各自的阶段分支显示；此处只把“地面模型”叠加到代价图等其他阶段。
      addCloud(renderer, ground.model_points, {105, 145, 210}, .58, state.point_size,
                       bounds, &cloud_points, true, display_focus);
    }
  }
  if (!relative_stage && show_path) addPath(renderer, &path, bounds);
  if (!relative_stage && show_vehicle) addVehicle(renderer, &path, &vehicle, &costmap, bounds);

  vtkNew<vtkAxesActor> axes;
  const double axis = bounds.span() * .16;
  axes->SetTotalLength(axis, axis, axis);
  if (bounds.valid()) axes->SetPosition(bounds.min_x, bounds.min_y, bounds.min_z);
  axes->SetShaftTypeToLine();
  axes->AxisLabelsOff();
  renderer->AddActor(axes);
  state.stage_description = embeddedOverlayDescription(title, state.stage, ground, costmap, path,
      vehicle, relative_stage, show_patches, state.route_status);
  addEmbeddedOverlay(renderer, state.stage, state.height);
  if (display_focus) {
    focusEmbeddedCamera(renderer, bounds.valid() ? bounds : focus,
        (focus.min_x + focus.max_x) * .5, (focus.min_y + focus.max_y) * .5, focus.max_y - focus.min_y);
    std::cout << "[VTK ROI] " << embeddedStageName(state.stage) << "：窗口内显示点云 " << cloud_points
              << "，地面 " << highlight_points << "，剔除/非地面 " << rejected_points << '\n';
  } else if (reset_camera) setEmbeddedCamera(renderer, bounds, top_view);
  else renderer->ResetCameraClippingRange();
  return bounds;
}

void zoomEmbeddedCamera(vtkRenderer* renderer, double factor) {
  auto* camera = renderer->GetActiveCamera();
  if (camera->GetParallelProjection()) {
    camera->SetParallelScale(std::clamp(camera->GetParallelScale() / factor, 1e-3, 1e9));
  } else {
    camera->Dolly(factor);
  }
  renderer->ResetCameraClippingRange();
}

void rotateEmbeddedCamera(vtkRenderer* renderer, double dx, double dy) {
  auto* camera = renderer->GetActiveCamera();
  camera->Azimuth(dx * .35);
  camera->Elevation(-dy * .35);
  camera->OrthogonalizeViewUp();
  renderer->ResetCameraClippingRange();
}

void panEmbeddedCamera(vtkRenderer* renderer, const EmbeddedState& state, double dx, double dy) {
  auto* camera = renderer->GetActiveCamera();
  double position[3];
  double focal[3];
  double direction[3];
  double view_up[3];
  camera->GetPosition(position);
  camera->GetFocalPoint(focal);
  camera->GetDirectionOfProjection(direction);
  camera->GetViewUp(view_up);
  double right[] = {direction[1] * view_up[2] - direction[2] * view_up[1],
                    direction[2] * view_up[0] - direction[0] * view_up[2],
                    direction[0] * view_up[1] - direction[1] * view_up[0]};
  const double right_length = std::sqrt(right[0] * right[0] + right[1] * right[1] + right[2] * right[2]);
  if (right_length < 1e-9) return;
  for (double& value : right) value /= right_length;
  double up[] = {right[1] * direction[2] - right[2] * direction[1],
                 right[2] * direction[0] - right[0] * direction[2],
                 right[0] * direction[1] - right[1] * direction[0]};
  const double distance = std::sqrt((position[0] - focal[0]) * (position[0] - focal[0]) +
                                    (position[1] - focal[1]) * (position[1] - focal[1]) +
                                    (position[2] - focal[2]) * (position[2] - focal[2]));
  const double world_height = camera->GetParallelProjection()
                                  ? camera->GetParallelScale() * 2.0
                                  : distance * 2.0 * std::tan(camera->GetViewAngle() * 3.141592653589793 / 360.0);
  const double scale = world_height / std::max(1, state.height);
  const double offset_x = -dx * scale;
  const double offset_y = dy * scale;
  for (int i = 0; i < 3; ++i) {
    position[i] += right[i] * offset_x + up[i] * offset_y;
    focal[i] += right[i] * offset_x + up[i] * offset_y;
  }
  camera->SetPosition(position);
  camera->SetFocalPoint(focal);
  renderer->ResetCameraClippingRange();
}

using EmbeddedRebuild = std::function<Bounds(bool reset_camera)>;
using EmbeddedRender = std::function<bool()>;
using EmbeddedStageSupport = std::function<bool(EmbeddedStage, std::string& error)>;

enum class EmbeddedCommandResult { NotHandled, Handled, Close };

// 导航视图与原生输出视图共用的纯交互命令。规划命令由导航视图单独处理，
// 原生输出永远不会进入规划分支。
EmbeddedCommandResult handleEmbeddedViewCommand(
    const std::string& command, std::istringstream& input, vtkRenderer* renderer,
    vtkRenderWindow* window, EmbeddedState& state, Bounds& bounds,
    const EmbeddedRebuild& rebuild, const EmbeddedRender& render,
    const EmbeddedStageSupport& stage_supported) {
  if (command == "view") {
    std::string stage_name;
    std::string region_mask_text;
    std::string overlay_mask_text;
    std::string width_text;
    std::string height_text;
    std::string point_size_text;
    std::string extra;
    EmbeddedStage stage;
    int region_mask = 0;
    int overlay_mask = 0;
    int width = 0;
    int height = 0;
    int point_size = 1;
    bool valid = static_cast<bool>(input >> stage_name >> region_mask_text >> overlay_mask_text >> width_text >> height_text);
    bool point_size_valid = true;
    if (valid && (input >> point_size_text)) {
      point_size_valid = parseEmbeddedInteger(point_size_text, 1, 20, point_size);
    }
    if (!point_size_valid) {
      embeddedError("点大小必须是1到20之间的整数像素值");
      return EmbeddedCommandResult::Handled;
    }
    if (input >> extra) {
      embeddedError("view 命令参数过多");
      return EmbeddedCommandResult::Handled;
    }
    if (!valid || !parseEmbeddedStage(stage_name, stage) ||
        !parseEmbeddedInteger(region_mask_text, 0, 255, region_mask) ||
        !parseEmbeddedInteger(overlay_mask_text, 0, 63, overlay_mask) ||
        !parseEmbeddedInteger(width_text, 320, 1920, width) ||
        !parseEmbeddedInteger(height_text, 240, 1080, height)) {
      embeddedError("view 格式应为：view 阶段 0-255区域掩码 0-63叠加掩码 宽 高 [点大小1-20整数像素]");
      return EmbeddedCommandResult::Handled;
    }
    std::string error;
    if (!stage_supported(stage, error)) {
      embeddedError(error.empty() ? "当前视图不支持该阶段" : error);
      return EmbeddedCommandResult::Handled;
    }
    const bool stage_changed = state.stage != stage;
    state.stage = stage;
    state.region_mask = static_cast<uint8_t>(region_mask);
    state.overlay_mask = static_cast<uint8_t>(overlay_mask);
    state.width = width;
    state.height = height;
    state.point_size = point_size;
    window->SetSize(state.width, state.height);
    bounds = rebuild(stage_changed);
    render();
    return EmbeddedCommandResult::Handled;
  }
  if (command == "focus") {
    std::string x_text;
    std::string y_text;
    std::string height_text;
    std::string extra;
    double x = 0.0;
    double y = 0.0;
    double world_height = 0.0;
    if (!(input >> x_text >> y_text >> height_text) || (input >> extra) ||
        !parseEmbeddedNumber(x_text, -1000000.0, 1000000.0, x) ||
        !parseEmbeddedNumber(y_text, -1000000.0, 1000000.0, y) ||
        !parseEmbeddedNumber(height_text, 1e-3, 1000000.0, world_height)) {
      embeddedError("focus 格式应为：focus X Y 视野高度；坐标范围为 -1000000 到 1000000，高度为 0.001 到 1000000");
      return EmbeddedCommandResult::Handled;
    }
    state.focus = bounds;
    // 图层全隐藏时仍允许按用户给出的 XY 建立相机；导航视图沿用旧的零高程兜底，
    // 原生视图只调整相机，绝不借此绘制虚构的地面或代价地图。
    if (!state.focus.valid()) state.focus.min_z = state.focus.max_z = 0.0;
    const double half_width = world_height * .5 * state.width / state.height;
    state.focus.min_x = x - half_width;
    state.focus.max_x = x + half_width;
    state.focus.min_y = y - world_height * .5;
    state.focus.max_y = y + world_height * .5;
    bounds = rebuild(false);
    render();
    return EmbeddedCommandResult::Handled;
  }
  const auto restore_full_clouds = [&]() {
    if (!state.focus.valid()) return;
    state.focus = Bounds{};
    // 恢复全量演员而保留当前相机，防止交互离开局部窗口后出现空白。
    bounds = rebuild(false);
  };
  if (command == "drag") {
    std::string mode;
    std::string dx_text;
    std::string dy_text;
    std::string extra;
    double dx = 0.0;
    double dy = 0.0;
    if (!(input >> mode >> dx_text >> dy_text) || (input >> extra) ||
        !parseEmbeddedNumber(dx_text, -1000.0, 1000.0, dx) ||
        !parseEmbeddedNumber(dy_text, -1000.0, 1000.0, dy)) {
      embeddedError("drag 格式应为：drag rotate|pan|zoom dx dy，数值范围为 -1000 到 1000");
      return EmbeddedCommandResult::Handled;
    }
    if (mode != "rotate" && mode != "pan" && mode != "zoom") {
      embeddedError("drag 模式只能是 rotate、pan 或 zoom");
      return EmbeddedCommandResult::Handled;
    }
    restore_full_clouds();
    if (mode == "rotate") rotateEmbeddedCamera(renderer, dx, dy);
    else if (mode == "pan") panEmbeddedCamera(renderer, state, dx, dy);
    else zoomEmbeddedCamera(renderer, std::exp(-dy * .01));
    render();
    return EmbeddedCommandResult::Handled;
  }
  if (command == "wheel") {
    std::string delta_text;
    std::string extra;
    double delta = 0.0;
    if (!(input >> delta_text) || (input >> extra) ||
        !parseEmbeddedNumber(delta_text, -1000.0, 1000.0, delta)) {
      embeddedError("wheel 格式应为：wheel deltaY，范围为 -1000 到 1000");
      return EmbeddedCommandResult::Handled;
    }
    restore_full_clouds();
    zoomEmbeddedCamera(renderer, std::exp(-delta * .0015));
    render();
    return EmbeddedCommandResult::Handled;
  }
  if (command == "reset") {
    std::string extra;
    if (input >> extra) {
      embeddedError("reset 不接受参数");
      return EmbeddedCommandResult::Handled;
    }
    restore_full_clouds();
    setEmbeddedCamera(renderer, bounds, isTopStage(state.stage));
    render();
    return EmbeddedCommandResult::Handled;
  }
  if (command == "close") {
    std::string extra;
    if (input >> extra) {
      embeddedError("close 不接受参数");
      return EmbeddedCommandResult::Handled;
    }
    return EmbeddedCommandResult::Close;
  }
  return EmbeddedCommandResult::NotHandled;
}

bool nativeStageSupported(const NativeOutput& output, EmbeddedStage stage, std::string& error) {
  if (stage == EmbeddedStage::Raw || stage == EmbeddedStage::Terrain) return true;
  if (output.backend_id == "csf" &&
      (stage == EmbeddedStage::Segmentation || stage == EmbeddedStage::Ground ||
       stage == EmbeddedStage::Obstacles)) return true;
  if (output.backend_id == "grid_map") {
    error = "grid_map 原生输出只支持 raw 和 terrain 阶段；它没有上游逐点分割结果";
  } else {
    error = "原生输出只支持 raw、terrain，CSF 另支持 segmentation、ground、obstacles";
  }
  return false;
}

const char* nativeEmbeddedStageName(EmbeddedStage stage) {
  switch (stage) {
    case EmbeddedStage::Raw: return "完整原始输入";
    case EmbeddedStage::Terrain: return "上游原生模型";
    case EmbeddedStage::Segmentation: return "CSF 原生分割";
    case EmbeddedStage::Ground: return "CSF 原生地面";
    case EmbeddedStage::Obstacles: return "CSF 原生非地面";
    default: return "不支持的原生阶段";
  }
}

std::string embeddedNativeOverlayDescription(const NativeOutput& output,
                                             const std::string& title,
                                             EmbeddedStage stage, bool model_visible) {
  std::ostringstream text;
  text << title << " | 原生输出 | " << nativeEmbeddedStageName(stage)
       << "\n后端：" << output.backend_label << "（" << output.backend_id;
  if (!output.backend_revision.empty()) text << " @ " << output.backend_revision;
  text << "）";
  if (stage == EmbeddedStage::Raw) {
    text << "\n按高度着色=完整原始输入点云（全量数据保留，画面按显示上限抽样）；未执行项目去噪、地面适配或代价地图构建";
  } else if (stage == EmbeddedStage::Terrain) {
    if (model_visible) {
      text << "\n按高度着色=上游原生模型点；模型存在不等于真实观测、自由地面或可通行";
    } else {
      text << "\n当前视野没有有效上游高程；相机范围仅取原始输入，未绘制假模型";
    }
  } else if (stage == EmbeddedStage::Segmentation) {
    text << "\n绿=CSF 上游原生地面索引，红=CSF 上游原生非地面索引";
  } else if (stage == EmbeddedStage::Ground) {
    text << "\n绿=CSF 上游原生地面索引";
  } else if (stage == EmbeddedStage::Obstacles) {
    text << "\n红=CSF 上游原生非地面索引";
  }
  text << "\n此视图不构建代价地图，不能进行车辆检查或路径规划";
  return text.str();
}

void addEmbeddedNativeOverlay(vtkRenderer* renderer, EmbeddedStage stage, int height) {
  const std::string title = nativeEmbeddedStageName(stage);
  vtkNew<vtkTextActor> actor;
  actor->SetInput(title.c_str());
  actor->SetDisplayPosition(12, std::max(12, height - 50));
  useChineseFont(actor->GetTextProperty());
  actor->GetTextProperty()->SetFontSize(14);
  actor->GetTextProperty()->SetColor(.95, .97, 1.0);
  actor->GetTextProperty()->SetBackgroundColor(.03, .04, .07);
  actor->GetTextProperty()->SetBackgroundOpacity(.72);
  renderer->AddActor2D(actor);
}

bool addCloudBounds(const CloudPtr& cloud, Bounds& bounds, const Bounds* display_focus) {
  if (!cloud) return false;
  bool added = false;
  for (const auto& point : cloud->points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z) ||
        (display_focus && (point.x < display_focus->min_x || point.x > display_focus->max_x ||
                           point.y < display_focus->min_y || point.y > display_focus->max_y))) continue;
    bounds.add(point.x, point.y, point.z);
    added = true;
  }
  return added;
}

Bounds buildEmbeddedNativeScene(vtkRenderer* renderer, EmbeddedState& state,
                                const NativeOutput& output, const std::string& title,
                                bool reset_camera) {
  renderer->RemoveAllViewProps();
  Bounds bounds;
  size_t input_points = 0;
  size_t model_points = 0;
  size_t ground_points = 0;
  size_t obstacle_points = 0;
  Bounds focus = state.focus;
  if (focus.valid()) {
    const double center_x = (focus.min_x + focus.max_x) * .5;
    const double half_width = (focus.max_y - focus.min_y) * .5 * state.width / state.height;
    focus.min_x = center_x - half_width;
    focus.max_x = center_x + half_width;
  }
  const Bounds* display_focus = focus.valid() ? &focus : nullptr;
  switch (state.stage) {
    case EmbeddedStage::Raw:
      addCloud(renderer, output.raw, {105, 145, 170}, .72, state.point_size,
               bounds, &input_points, true,
               display_focus);
      break;
    case EmbeddedStage::Terrain:
      // 原生模型必须完整保留有效格心/布料节点，不能由全图显示抽样伪造模型缺失。
      addCloud(renderer, output.model, {105, 145, 210}, .82, state.point_size,
               bounds, &model_points, true,
               display_focus, std::numeric_limits<size_t>::max());
      // grid_map 的原生 elevation 可以全部为 NaN。此时只借原始输入建立相机范围，
      // 不向场景添加原始点，避免把无高程模型伪装成地面模型。
      if (model_points == 0) addCloudBounds(output.raw, bounds, display_focus);
      break;
    case EmbeddedStage::Segmentation:
      if ((state.overlay_mask & 1U) != 0) {
        addCloud(renderer, output.ground, {52, 228, 105}, .95, state.point_size,
                 bounds, &ground_points, false,
                 display_focus);
      }
      if ((state.overlay_mask & 2U) != 0) {
        addCloud(renderer, output.obstacles, {238, 76, 66}, .92, state.point_size,
                 bounds, &obstacle_points, false,
                 display_focus);
      }
      break;
    case EmbeddedStage::Ground:
      addCloud(renderer, output.ground, {52, 228, 105}, .95, state.point_size,
               bounds, &ground_points, false,
               display_focus);
      break;
    case EmbeddedStage::Obstacles:
      addCloud(renderer, output.obstacles, {238, 76, 66}, .92, state.point_size,
               bounds, &obstacle_points, false,
               display_focus);
      break;
    default:
      break;
  }
  vtkNew<vtkAxesActor> axes;
  const double axis = bounds.span() * .16;
  axes->SetTotalLength(axis, axis, axis);
  if (bounds.valid()) axes->SetPosition(bounds.min_x, bounds.min_y, bounds.min_z);
  axes->SetShaftTypeToLine();
  axes->AxisLabelsOff();
  renderer->AddActor(axes);
  state.stage_description = embeddedNativeOverlayDescription(output, title, state.stage,
                                                              model_points != 0);
  addEmbeddedNativeOverlay(renderer, state.stage, state.height);
  if (display_focus) {
    focusEmbeddedCamera(renderer, bounds.valid() ? bounds : focus,
                        (focus.min_x + focus.max_x) * .5,
                        (focus.min_y + focus.max_y) * .5,
                        focus.max_y - focus.min_y);
    std::cout << "[VTK ROI] 原生 " << nativeEmbeddedStageName(state.stage)
              << "：输入 " << input_points << "，模型 " << model_points
              << "，地面 " << ground_points << "，非地面 " << obstacle_points << '\n';
  } else if (reset_camera) {
    setEmbeddedCamera(renderer, bounds, false);
  } else {
    renderer->ResetCameraClippingRange();
  }
  return bounds;
}

}  // namespace

void showVtk(const VtkScene& scene, const std::string& title, const std::string& screenshot,
             bool interactive) {
  vtkNew<vtkRenderer> renderer;
  renderer->SetBackground(0.035, 0.045, 0.070);
  renderer->SetBackground2(0.10, 0.12, 0.17);
  renderer->GradientBackgroundOn();

  Bounds bounds;
  std::array<size_t, 8> region_counts{};
  if (scene.ground_completion && scene.costmap) {
    addGroundCompletion(renderer, *scene.costmap, bounds);
  } else if (scene.top_view && scene.costmap && hasLayerMask(*scene.costmap)) {
    addTopCostmapImage(renderer, *scene.costmap, bounds, region_counts, 0xff);
  } else {
    addCostmap(renderer, scene.costmap, bounds, region_counts);
  }
  size_t cloud_points = 0;
  size_t highlight_points = 0;
  size_t rejected_points = 0;
  const bool filter_comparison = scene.cloud && scene.rejected;
  addCloud(renderer, scene.cloud, filter_comparison ? Rgb{70, 185, 230} : Rgb{105, 145, 170},
           filter_comparison ? .88 : .56, filter_comparison ? 3 : 2, bounds, &cloud_points,
           !filter_comparison);
  addCloud(renderer, scene.highlight, {52, 228, 105}, 0.95, 4, bounds, &highlight_points);
  addCloud(renderer, scene.rejected, {238, 76, 66}, 0.92, 4, bounds, &rejected_points);
  addPlanePatches(renderer, scene.patches, bounds);
  addPath(renderer, scene.path, bounds);
  addVehicle(renderer, scene.path, scene.vehicle, scene.costmap, bounds);

  vtkNew<vtkAxesActor> axes;
  const double axis = bounds.span() * 0.16;
  axes->SetTotalLength(axis, axis, axis);
  if (bounds.valid()) axes->SetPosition(bounds.min_x, bounds.min_y, bounds.min_z);
  axes->SetShaftTypeToLine();
  axes->AxisLabelsOff();
  renderer->AddActor(axes);
  addOverlay(renderer, scene, region_counts, cloud_points, highlight_points, rejected_points);
  const bool patch_stage = scene.patches && scene.cloud && !scene.highlight && !scene.rejected;
  addTitle(renderer, patch_stage ? "3 粗候选与连续局部地面" : title, 820);

  vtkNew<vtkRenderWindow> window;
  window->AddRenderer(renderer);
  window->SetWindowName(title.c_str());
  window->SetSize(1280, 820);
  if (!interactive) window->SetOffScreenRendering(1);
  setCamera(renderer, bounds, scene.top_view);

  if (interactive) {
    vtkNew<vtkRenderWindowInteractor> interactor;
    interactor->SetRenderWindow(window);
    vtkNew<vtkInteractorStyleTrackballCamera> style;
    style->SetDefaultRenderer(renderer);
    interactor->SetInteractorStyle(style);
    vtkNew<vtkTextActor> controls;
    controls->SetInput("左键拖动：旋转 | 中键 / Shift+左键：平移 | 滚轮 / 右键：缩放 | R：重置视角");
    controls->SetDisplayPosition(16, 764);
    useChineseFont(controls->GetTextProperty());
    controls->GetTextProperty()->SetFontSize(16);
    controls->GetTextProperty()->SetColor(0.95, 0.97, 1.0);
    renderer->AddActor2D(controls);
    interactor->Initialize();
    window->Render();
    savePng(window, screenshot);
    std::cout << "[VTK] " << title << " — 左键旋转，中键平移，滚轮缩放，R重置；关闭窗口继续…\n";
    interactor->Start();
  } else {
    window->Render();
    savePng(window, screenshot);
    window->Finalize();
  }
}

void showEmbeddedVtk(const DebugStages& stages, const GroundResult& ground, const Costmap& costmap,
                     const std::vector<PathPoint>& initial_path, const PlanResult& initial_plan,
                     const PipelineOptions& options,
                     const PlannerOptions& initial_planner,
                     const std::string& title, const std::string& frame_path) {
  if (frame_path.empty()) throw std::runtime_error("内嵌VTK缺少帧图像路径");
  auto path = initial_path;
  auto vehicle = options.vehicle;
  vtkNew<vtkRenderer> renderer;
  renderer->SetBackground(.035, .045, .070);
  renderer->SetBackground2(.10, .12, .17);
  renderer->GradientBackgroundOn();
  vtkNew<vtkRenderWindow> window;
  window->AddRenderer(renderer);
  window->SetOffScreenRendering(1);

  EmbeddedState state;
  state.route_status = lowObstacleRouteStatus(initial_plan);
  window->SetSize(state.width, state.height);
  Bounds bounds = buildEmbeddedScene(renderer, state, stages, ground, costmap, path, vehicle,
                                     title, true);
  std::uint64_t frame_number = 0;
  const auto render_frame = [&]() {
    try {
      saveStageDescription(frame_path, state.stage_description);
      window->SetSize(state.width, state.height);
      window->Render();
      savePng(window, frame_path);
      std::cout << "@@VTK_FRAME " << ++frame_number << '\n' << std::flush;
      return true;
    } catch (const std::exception& error) {
      embeddedError(std::string("渲染帧失败：") + error.what());
      return false;
    }
  };
  if (!render_frame()) {
    window->Finalize();
    return;
  }
  const auto restore_full_clouds = [&]() {
    if (!state.focus.valid()) return;
    state.focus = Bounds{};
    // 保留当前相机；平移、旋转、缩放恢复全图演员，避免离开局部窗口后只见空白。
    bounds = buildEmbeddedScene(renderer, state, stages, ground, costmap, path, vehicle, title, false);
  };

  std::string line;
  while (std::getline(std::cin, line)) {
    std::istringstream input(line);
    std::string command;
    if (!(input >> command)) {
      embeddedError("命令为空");
      continue;
    }
    if (command == "check" || command == "plan") {
      // 同一地图会话仅调整规划参数，车高和净空仍取建图时的固定值。
      std::string id_text;
      std::uint64_t id = 0;
      const auto fail = [&](const std::string& message) {
        PlanResult result;result.message = message;
        std::cout << "@@NAV_RESULT " << id << " {\"ok\":false,"
                  << planResultJson(result).substr(1) << '\n' << std::flush;
      };
      if (!(input >> id_text) || id_text.empty() ||
          id_text.find_first_not_of("0123456789") != std::string::npos) {
        fail("导航请求编号必须为正整数");continue;
      }
      try { id = std::stoull(id_text); } catch (const std::exception&) { id = 0; }
      if (id == 0 || id > 9007199254740991ULL) {
        id = 0;fail("导航请求编号超出有效范围");continue;
      }
      auto requested_vehicle = options.vehicle;
      auto planner = initial_planner;
      const auto read_number = [&](double minimum, double maximum, double& value) {
        std::string text;
        return static_cast<bool>(input >> text) && parseEmbeddedNumber(text, minimum, maximum, value);
      };
      std::string reverse_text, smooth_text, count_text;
      int count = 0;
      if (!read_number(0, 100, requested_vehicle.length) || requested_vehicle.length <= 0 ||
          !read_number(0, 100, requested_vehicle.width) || requested_vehicle.width <= 0 ||
          !read_number(0, 10, requested_vehicle.safety_margin) ||
          !read_number(0, 1000, requested_vehicle.min_turn_radius) || requested_vehicle.min_turn_radius <= 0 ||
          !(input >> planner.planner >> reverse_text >> smooth_text >> count_text) ||
          (planner.planner != "hybrid" && planner.planner != "grid") ||
          (reverse_text != "0" && reverse_text != "1") ||
          (smooth_text != "0" && smooth_text != "1") ||
          !parseEmbeddedInteger(count_text, command == "check" ? 1 : 2, 256, count)) {
        fail("导航格式应为 check|plan 编号 长 宽 安全余量 转弯半径 hybrid|grid 倒车0|1 平滑0|1 点数 X Y yaw|auto…");
        continue;
      }
      planner.allow_reverse = reverse_text == "1";
      planner.smooth = smooth_text == "1";
      std::vector<PathPoint> waypoints;
      for (int i = 0; i < count; ++i) {
        PathPoint point;std::string yaw_text;
        if (!read_number(-1000000, 1000000, point.x) ||
            !read_number(-1000000, 1000000, point.y) || !(input >> yaw_text)) break;
        if (yaw_text == "auto") point.yaw = missingHeight;
        else if (!parseEmbeddedNumber(yaw_text, -1000000, 1000000, point.yaw)) break;
        waypoints.push_back(point);
      }
      std::string extra;
      if (waypoints.size() != static_cast<size_t>(count) || (input >> extra)) {
        fail("路径点数量或坐标无效；坐标、航向必须为有限数值，未指定航向应填写 auto");continue;
      }
      if (options.enable_inflation &&
          (requested_vehicle.length != options.vehicle.length ||
           requested_vehicle.width != options.vehicle.width ||
           requested_vehicle.safety_margin != options.vehicle.safety_margin)) {
        fail("已启用地图膨胀，修改车长、车宽或安全余量后需要重新构建代价地图");continue;
      }
      try {
        const auto started = std::chrono::steady_clock::now();
        if (command == "check") {
          const auto checks = checkWaypoints(costmap, requested_vehicle, waypoints, planner);
          std::cout << "@@NAV_RESULT " << id << " {\"ok\":true,\"checks\":"
                    << waypointChecksJson(checks) << "}\n" << std::flush;
        } else {
          const auto result = planWaypoints(costmap, requested_vehicle, waypoints, planner);
          const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
              std::chrono::steady_clock::now() - started).count();
          std::string error;
          if (!exportPlanForUi(result, std::filesystem::u8path(frame_path).parent_path().u8string(), error)) {
            fail(error);continue;
          }
          // 先返回规划结果，Electron 可以立即更新路线；后续 VTK 刷帧属于视图更新，不再改变规划成败。
          std::cout << "@@NAV_RESULT " << id << " {\"ok\":true,\"elapsed_ms\":" << elapsed << ','
                    << planResultJson(result).substr(1) << '\n' << std::flush;
          path = result.path;
          vehicle = requested_vehicle;
          state.route_status = lowObstacleRouteStatus(result);
          try {
            bounds = buildEmbeddedScene(renderer, state, stages, ground, costmap, path, vehicle, title, false);
            render_frame();
          } catch (const std::exception& view_error) {
            embeddedError(std::string("规划结果已返回，但刷新内嵌视图失败：") + view_error.what());
          }
        }
      } catch (const std::exception& error) { fail(std::string("导航请求失败：") + error.what()); }
      continue;
    }
    const auto common = handleEmbeddedViewCommand(
        command, input, renderer, window, state, bounds,
        [&](bool reset_camera) {
          return buildEmbeddedScene(renderer, state, stages, ground, costmap, path, vehicle, title,
                                    reset_camera);
        },
        render_frame,
        [](EmbeddedStage, std::string&) { return true; });
    if (common == EmbeddedCommandResult::Close) break;
    if (common == EmbeddedCommandResult::Handled) continue;
    embeddedError("未知命令，仅支持 check、plan、view、focus、drag、wheel、reset、close");
  }
  window->Finalize();
}

void showEmbeddedNativeVtk(const NativeOutput& output, const std::string& title,
                           const std::string& frame_path) {
  if (frame_path.empty()) throw std::runtime_error("原生内嵌VTK缺少帧图像路径");
  if (!output.raw || output.raw->empty()) throw std::runtime_error("原生输出缺少完整输入点云");
  if (output.backend_id != "grid_map" && output.backend_id != "csf") {
    throw std::runtime_error("原生内嵌VTK只支持 grid_map 或 csf 输出");
  }

  vtkNew<vtkRenderer> renderer;
  renderer->SetBackground(.035, .045, .070);
  renderer->SetBackground2(.10, .12, .17);
  renderer->GradientBackgroundOn();
  vtkNew<vtkRenderWindow> window;
  window->AddRenderer(renderer);
  window->SetOffScreenRendering(1);

  EmbeddedState state;
  // 原生入口首先展示上游模型，避免把完整输入点云误当作已经完成的导航地图。
  state.stage = EmbeddedStage::Terrain;
  window->SetSize(state.width, state.height);
  Bounds bounds = buildEmbeddedNativeScene(renderer, state, output, title, true);
  if (!bounds.valid()) {
    window->Finalize();
    throw std::runtime_error("原生输出没有有限坐标的完整输入点云");
  }
  std::uint64_t frame_number = 0;
  const auto render_frame = [&]() {
    try {
      saveStageDescription(frame_path, state.stage_description);
      window->SetSize(state.width, state.height);
      window->Render();
      savePng(window, frame_path);
      std::cout << "@@VTK_FRAME " << ++frame_number << '\n' << std::flush;
      return true;
    } catch (const std::exception& error) {
      embeddedError(std::string("渲染原生帧失败：") + error.what());
      return false;
    }
  };
  if (!render_frame()) {
    window->Finalize();
    return;
  }

  std::string line;
  while (std::getline(std::cin, line)) {
    std::istringstream input(line);
    std::string command;
    if (!(input >> command)) {
      embeddedError("命令为空");
      continue;
    }
    const auto common = handleEmbeddedViewCommand(
        command, input, renderer, window, state, bounds,
        [&](bool reset_camera) {
          return buildEmbeddedNativeScene(renderer, state, output, title, reset_camera);
        },
        render_frame,
        [&](EmbeddedStage stage, std::string& error) {
          return nativeStageSupported(output, stage, error);
        });
    if (common == EmbeddedCommandResult::Close) break;
    if (common == EmbeddedCommandResult::Handled) continue;
    embeddedError("原生输出仅支持 view、focus、drag、wheel、reset、close；不支持代价地图、车辆检查或路径规划");
  }
  window->Finalize();
}

}  // namespace pcdnav
