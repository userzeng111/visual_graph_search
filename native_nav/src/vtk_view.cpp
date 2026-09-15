#include "pcdnav/core.hpp"

#include <vtkActor.h>
#include <vtkCellArray.h>
#include <vtkFloatArray.h>
#include <vtkInteractorStyleTrackballCamera.h>
#include <vtkNew.h>
#include <vtkPointData.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkPolyDataMapper.h>
#include <vtkProperty.h>
#include <vtkRenderWindow.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkRenderer.h>
#include <vtkUnsignedCharArray.h>

namespace pcdnav {

void showCloudVtk(const CloudPtr& cloud, const std::string& title,
                  const Plane* plane, bool block) {
  vtkNew<vtkPoints> pts;
  vtkNew<vtkUnsignedCharArray> colors;
  colors->SetNumberOfComponents(3);
  colors->SetName("Colors");
  if (cloud) {
    float zmin = 1e9f, zmax = -1e9f;
    for (const auto& p : cloud->points) {
      zmin = std::min(zmin, p.z);
      zmax = std::max(zmax, p.z);
    }
    float span = std::max(1e-6f, zmax - zmin);
    for (const auto& p : cloud->points) {
      pts->InsertNextPoint(p.x, p.y, p.z);
      float t = (p.z - zmin) / span;
      unsigned char rgb[3] = {
          static_cast<unsigned char>(255 * std::min(1.f, std::max(0.f, 1.5f * t - 0.2f))),
          static_cast<unsigned char>(255 * std::min(1.f, std::max(0.f, 1.f - std::fabs(t - 0.5f) * 2.f))),
          static_cast<unsigned char>(255 * std::min(1.f, std::max(0.f, 1.2f - 1.5f * t)))};
      colors->InsertNextTypedTuple(rgb);
    }
  }
  vtkNew<vtkCellArray> verts;
  if (cloud) {
    for (vtkIdType i = 0; i < static_cast<vtkIdType>(cloud->size()); ++i) {
      verts->InsertNextCell(1);
      verts->InsertCellPoint(i);
    }
  }
  vtkNew<vtkPolyData> poly;
  poly->SetPoints(pts);
  poly->SetVerts(verts);
  poly->GetPointData()->SetScalars(colors);

  vtkNew<vtkPolyDataMapper> mapper;
  mapper->SetInputData(poly);
  vtkNew<vtkActor> actor;
  actor->SetMapper(mapper);
  actor->GetProperty()->SetPointSize(2);

  vtkNew<vtkRenderer> ren;
  ren->AddActor(actor);
  ren->SetBackground(0.08, 0.09, 0.12);

  if (plane && cloud && !cloud->empty()) {
    double x0 = cloud->points[0].x, x1 = x0, y0 = cloud->points[0].y, y1 = y0;
    for (const auto& p : cloud->points) {
      x0 = std::min(x0, static_cast<double>(p.x));
      x1 = std::max(x1, static_cast<double>(p.x));
      y0 = std::min(y0, static_cast<double>(p.y));
      y1 = std::max(y1, static_cast<double>(p.y));
    }
    double cx = 0.5 * (x0 + x1), cy = 0.5 * (y0 + y1);
    double half = 0.35 * std::max(x1 - x0, y1 - y0);
    const int n = 20;
    vtkNew<vtkPoints> gp;
    for (int i = 0; i < n; ++i)
      for (int j = 0; j < n; ++j) {
        double x = cx - half + 2 * half * i / (n - 1);
        double y = cy - half + 2 * half * j / (n - 1);
        double z = plane->a * x + plane->b * y + plane->c;
        gp->InsertNextPoint(x, y, z);
      }
    vtkNew<vtkCellArray> quads;
    for (int i = 0; i < n - 1; ++i)
      for (int j = 0; j < n - 1; ++j) {
        vtkIdType p0 = i * n + j;
        quads->InsertNextCell(4);
        quads->InsertCellPoint(p0);
        quads->InsertCellPoint(p0 + 1);
        quads->InsertCellPoint(p0 + n + 1);
        quads->InsertCellPoint(p0 + n);
      }
    vtkNew<vtkPolyData> gpd;
    gpd->SetPoints(gp);
    gpd->SetPolys(quads);
    vtkNew<vtkPolyDataMapper> gm;
    gm->SetInputData(gpd);
    vtkNew<vtkActor> ga;
    ga->SetMapper(gm);
    ga->GetProperty()->SetColor(0.2, 0.9, 0.3);
    ga->GetProperty()->SetOpacity(0.35);
    ren->AddActor(ga);
  }

  vtkNew<vtkRenderWindow> win;
  win->AddRenderer(ren);
  win->SetWindowName(title.c_str());
  win->SetSize(1100, 800);
  ren->ResetCamera();
  if (!block) {
    win->Render();
    return;
  }
  vtkNew<vtkRenderWindowInteractor> iren;
  iren->SetRenderWindow(win);
  vtkNew<vtkInteractorStyleTrackballCamera> style;
  iren->SetInteractorStyle(style);
  iren->Initialize();
  win->Render();
  std::cout << "[VTK] " << title << " — 关闭窗口继续…\n";
  iren->Start();
}

}  // namespace pcdnav
