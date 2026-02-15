#include <bits/stdc++.h>
using namespace std;

#define PI 3.14159265358979323846

const double INF = 1e18;

struct Point {
  double lat, lon;
  Point(double lat = 0, double lon = 0) {
    this->lat = lat;
    this->lon = lon;
  }
};

struct Edge {
  int to;
  double weight;
};

double haversine(double lat1, double lon1, double lat2, double lon2) {
  double dlat = (lat2 - lat1) * PI / 180.0;
  double dlon = (lon2 - lon1) * PI / 180.0;
  double a = sin(dlat / 2) * sin(dlat / 2) + cos(lat1 * PI / 180.0) *
                                                 cos(lat2 * PI / 180.0) *
                                                 sin(dlon / 2) * sin(dlon / 2);
  return 2 * 6371 * atan2(sqrt(a), sqrt(1 - a));
}

struct CoordKey {
  long long latE6, lonE6;
  bool operator<(const CoordKey& o) const {
    if (latE6 != o.latE6) return latE6 < o.latE6;
    return lonE6 < o.lonE6;
  }
  bool operator==(const CoordKey& o) const {
    return latE6 == o.latE6 && lonE6 == o.lonE6;
  }
};

class Graph {
 public:
  map<int, vector<Edge>> adj;
  map<int, Point> nodes;
  int nextId = 0;
  map<CoordKey, int> coordToId;

  CoordKey makeKey(double lat, double lon) {
    return {(long long)round(lat * 1e6), (long long)round(lon * 1e6)};
  }

  int getNodeId(double lat, double lon) {
    auto key = makeKey(lat, lon);
    if (coordToId.count(key)) return coordToId[key];
    int id = nextId++;
    coordToId[key] = id;
    nodes[id] = Point(lat, lon);
    return id;
  }

  void addEdge(int from, int to, double weight) {
    adj[from].push_back({to, weight});
  }

  pair<int, bool> getNearestNode(double lat, double lon) {
    int nearest = -1;
    double minDist = INF;
    bool same = false;

    for (auto& [id, p] : nodes) {
      double d = haversine(lat, lon, p.lat, p.lon);
      if (d < minDist) {
        minDist = d;
        nearest = id;
      }
    }

    if (nearest != -1) {
      Point p = nodes[nearest];
      if (p.lat == lat && p.lon == lon) {
        same = true;
      }
    }

    return {nearest, same};
  }

  pair<map<int, double>, map<int, int>> dijkstra(int start) {
    map<int, double> dist;
    map<int, int> parent;
    priority_queue<pair<double, int>, vector<pair<double, int>>, greater<>> pq;

    for (auto& [id, _] : nodes) dist[id] = INF;
    dist[start] = 0;
    pq.push({0, start});

    while (!pq.empty()) {
      auto [d, u] = pq.top();
      pq.pop();
      if (d > dist[u]) continue;

      for (auto& e : adj[u]) {
        if (dist[u] + e.weight < dist[e.to]) {
          dist[e.to] = dist[u] + e.weight;
          parent[e.to] = u;
          pq.push({dist[e.to], e.to});
        }
      }
    }
    return {dist, parent};
  }

  vector<int> getPath(const map<int, int>& parent, int start, int dest) {
    vector<int> path;
    int v = dest;
    path.push_back(v);

    while (v != start) {
      auto it = parent.find(v);
      if (it == parent.end()) return {};
      v = it->second;
      path.push_back(v);
    }

    reverse(path.begin(), path.end());
    return path;
  }
};

bool parseRoadmap(const string& filename, Graph& g) {
  ifstream file(filename);
  if (!file) {
    cout << "Error: Cannot open " << filename << "\n";
    return false;
  }

  string line;
  int edgeCount = 0;

  while (getline(file, line)) {
    if (line.empty()) continue;

    stringstream ss(line);
    string streetName;
    getline(ss, streetName, ',');

    vector<Point> coords;
    string token;
    double lon, lat;

    while (getline(ss, token, ',')) {
      token.erase(remove_if(token.begin(), token.end(), ::isspace),
                  token.end());
      if (token == "0") break;

      lon = stod(token);
      if (!getline(ss, token, ',')) break;
      lat = stod(token);
      if (lat >= 20 && lat <= 26 && lon >= 88 && lon <= 93) {
        coords.push_back(Point(lat, lon));
      }
    }

    if (coords.size() < 2) continue;

    for (int i = 0; i < (int)coords.size() - 1; i++) {
      int from = g.getNodeId(coords[i].lat, coords[i].lon);
      int to = g.getNodeId(coords[i + 1].lat, coords[i + 1].lon);
      double dist = haversine(coords[i].lat, coords[i].lon, coords[i + 1].lat,
                              coords[i + 1].lon);

      g.addEdge(from, to, dist);
      g.addEdge(to, from, dist);
      edgeCount++;
    }
  }

  cout << "Loaded " << g.nodes.size() << " nodes and " << edgeCount << " edges"
       << "\n";
  return true;
}

void generateKML(string& filename, vector<Point>& route) {
  ofstream kml(filename);
  kml << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
  kml << "<kml xmlns=\"http://earth.google.com/kml/2.1\">\n";
  kml << "<Document>\n";
  kml << "<Style "
         "id=\"redLine\"><LineStyle><color>ff0000ff</color><width>3</width></"
         "LineStyle></Style>\n";
  kml << "<Placemark><styleUrl>#redLine</styleUrl>\n";
  kml << "<LineString><coordinates>\n";

  for (auto& p : route) {
    kml << p.lon << "," << p.lat << ",0\n";
  }

  kml << "</coordinates></LineString></Placemark>\n";
  kml << "</Document></kml>\n";
  kml.close();
}

void generateText(const string& filename, Point src, Point dest,
                  const vector<Point>& route, double totalDist, bool walkStart,
                  bool walkEnd) {
  ofstream txt(filename);
  txt << fixed << setprecision(16);
  txt << "Problem No: 1\n";
  txt << "Source: (" << src.lon << ", " << src.lat << ")\n";
  txt << "Destination: (" << dest.lon << ", " << dest.lat << ")\n";
  txt << "Total Distance: " << setprecision(16) << totalDist << " km\n\n";
  txt << setprecision(16);

  if (walkStart) {
    txt << "Walk from Source (" << src.lon << ", " << src.lat << ") to ("
        << route[1].lon << ", " << route[1].lat << ")\n";
  }

  int startIdx = walkStart ? 1 : 0;
  int endIdx = walkEnd ? (int)route.size() - 2 : (int)route.size() - 1;

  for (int i = startIdx; i < endIdx; i++) {
    int nextIdx = i + 1;

    if (i == startIdx && !walkStart) {
      txt << "Ride Car from Source (" << route[i].lon << ", " << route[i].lat
          << ") to (" << route[nextIdx].lon << ", " << route[nextIdx].lat
          << ")\n";
    } else if (nextIdx == endIdx && !walkEnd) {
      txt << "Ride Car from (" << route[i].lon << ", " << route[i].lat
          << ") to Destination (" << route[nextIdx].lon << ", "
          << route[nextIdx].lat << ")\n";
    } else {
      txt << "Ride Car from (" << route[i].lon << ", " << route[i].lat
          << ") to (" << route[nextIdx].lon << ", " << route[nextIdx].lat
          << ")\n";
    }
  }

  if (walkEnd) {
    int lastIdx = (int)route.size() - 2;
    txt << "Walk from (" << route[lastIdx].lon << ", " << route[lastIdx].lat
        << ") to Destination (" << dest.lon << ", " << dest.lat << ")\n";
  }

  txt.close();
}

int main() {
  cout << fixed << setprecision(16);

  Graph graph;

  if (!parseRoadmap("../../Dataset/Roadmap-Dhaka.csv", graph)) {
    return 1;
  }

  int it = 1;

  while (true) {
    cout << "\n Test Case " << it << " " << "\n";
    cout << "Enter source (longitude latitude) or -1 -1 to quit: ";

    double srcLon, srcLat, destLon, destLat;
    cin >> srcLon >> srcLat;

    if (srcLon == -1 && srcLat == -1) break;

    cout << "Enter destination (longitude latitude): ";
    cin >> destLon >> destLat;

    auto [srcNode, sameSource] = graph.getNearestNode(srcLat, srcLon);
    auto [destNode, sameDest] = graph.getNearestNode(destLat, destLon);

    Point srcPoint = graph.nodes[srcNode];
    Point destPoint = graph.nodes[destNode];

    cout << "Source nearest node " << srcNode << " at (" << srcPoint.lon << ", "
         << srcPoint.lat << ")";
    if (!sameSource) cout << " (not exact match - will walk)";
    cout << "\n";
    cout << "Destination nearest node " << destNode << " at (" << destPoint.lon
         << ", " << destPoint.lat << ")";
    if (!sameDest) cout << " (not exact match - will walk)";
    cout << "\n";

    auto [dist, parent] = graph.dijkstra(srcNode);

    if (dist[destNode] >= INF) {
      cout << "No path found!" << "\n";
      continue;
    }

    vector<int> pathNodes = graph.getPath(parent, srcNode, destNode);
    if (pathNodes.empty()) {
      cout << "No path found!" << "\n";
      continue;
    }

    cout << "Found path with " << pathNodes.size() << " nodes" << "\n";

    vector<Point> coOrds;
    for (int i = 0; i < (int)pathNodes.size(); i++) {
      coOrds.push_back(graph.nodes[pathNodes[i]]);
    }

    if (!sameSource && !sameDest) {
      coOrds.insert(coOrds.begin(), Point(srcLat, srcLon));
      coOrds.push_back(Point(destLat, destLon));
    } else if (!sameSource) {
      coOrds.insert(coOrds.begin(), Point(srcLat, srcLon));
    } else if (!sameDest) {
      coOrds.push_back(Point(destLat, destLon));
    }

    double totalDistance = dist[destNode];
    if (!sameSource) {
      totalDistance += haversine(srcLat, srcLon, srcPoint.lat, srcPoint.lon);
    }
    if (!sameDest) {
      totalDistance +=
          haversine(destPoint.lat, destPoint.lon, destLat, destLon);
    }

    cout << "Total distance: " << setprecision(16) << totalDistance << " km"
         << "\n";

    cout << "\n Output files" << "\n";
    string kmlFile = "Problem_1_it_" + to_string(it) + ".kml";
    string txtFile = "Problem_1_it_" + to_string(it) + ".txt";

    generateKML(kmlFile, coOrds);
    generateText(txtFile, Point(srcLat, srcLon), Point(destLat, destLon),
                 coOrds, totalDistance, !sameSource, !sameDest);

    cout << "Generated: " << kmlFile << "\n";
    cout << "Generated: " << txtFile << "\n";

    it++;
  }

  cout << "\nCompleted " << (it - 1) << " test cases" << "\n";
  return 0;
}
