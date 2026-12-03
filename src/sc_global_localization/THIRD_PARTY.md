# Third party sources
Scan Context: https://github.com/gisbi-kim/scancontext , checkout 93672835bb85e9c03fedf0fbaf2d0491df12161e.
The existing local adapter copies Scancontext.cpp/.h and helper headers into third_party/scancontext.
Original authors: Giseop Kim and Ayoung Kim. Retain original source notices.
Local descriptor radius is 40m (original 80m); recent-keyframe field is mutable.
Nanoflann and KDTree helper licensing notices are retained in their respective headers.
No separate LICENSE file was present in the inspected Scan Context checkout; this package does not relicense upstream source.

## Local ICP tracking
The ICP implementation and type aliases in src/local_tracking/localizers were copied from the existing FASTLIO2_ROS2/localizer package (icp_localizer.cpp/.h, commons.h). Its original permission notice is retained as licenses/localizer_LICENSE. The lifecycle/health tracking wrapper is the project-added localizer_tracking_node.cpp.
The integrated pipeline builds these files here and does not find or link the original localizer or custom interface package. Original localizer remains available for legacy use.
