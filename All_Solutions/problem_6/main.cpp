#include <bits/stdc++.h>
using namespace std;

double INF = 1e18;

struct Node {
  double lon, lat;

  bool operator<(const Node& other) const {
    if (lon != other.lon) return lon < other.lon;
    return lat < other.lat;
  }
};

struct Edge {
  int to;
  double dist;
  int mode;
};

struct PathEdge {
  int from;
  int to;
  double dist;
  int mode;
};

struct Time {
  int hour;
  int minute;
  double second;

  Time(int h = 0, int m = 0, double s = 0.0) : hour(h), minute(m), second(s) {}

  bool operator<=(const Time& other) const {
    if (hour != other.hour) return hour < other.hour;
    if (minute != other.minute) return minute < other.minute;
    return second <= other.second;
  }

  bool operator>(const Time& other) const { return !(*this <= other); }
};

map<Node, int> nodeToID;
vector<Node> idToNode;
map<int, string> idToStationName;

vector<vector<Edge>> graph;

int getID(Node p) {
  if (nodeToID.count(p)) {
    return nodeToID[p];
  }

  int id = nodeToID.size();
  nodeToID[p] = id;
  idToNode.push_back(p);

  graph.resize(id + 1);
  return id;
}

double haversine(Node p1, Node p2) {
  const double R = 6371.0;
  const double PI = 3.14159265358979323846;

  double lat1InRad = ((p1.lat) * PI) / 180.0;
  double lat2InRad = ((p2.lat) * PI) / 180.0;

  double latDiff = p2.lat - p1.lat;
  double lonDiff = p2.lon - p1.lon;

  double latDiffInRad = (latDiff * PI) / 180.0;
  double lonDiffInRad = (lonDiff * PI) / 180.0;

  double a = sin(latDiffInRad / 2) * sin(latDiffInRad / 2) +
             cos(lat1InRad) * cos(lat2InRad) * sin(lonDiffInRad / 2) *
                 sin(lonDiffInRad / 2);

  double c = 2 * atan2(sqrt(a), sqrt(1 - a));

  return R * c;
}

double getCost(double distance, int mode) {
  if (mode == 1) return distance * 20.0;
  if (mode == 2) return distance * 5.0;
  if (mode == 3) return distance * 10.0;
  if (mode == 4) return distance * 7.0;
  return 0.0;
}

double getSpeed(int mode) {
  if (mode == 1) return 20.0;
  if (mode == 2) return 15.0;
  if (mode == 3) return 12.0;
  if (mode == 4) return 10.0;
  return 20.0;
}

int getWaitTime(Time t, int mode) {
  if (mode == 1) return 0;

  int currentMinute = t.minute;

  if (mode == 2) {
    int nextDeparture = ((currentMinute / 5) + 1) * 5;
    if (nextDeparture > 60) nextDeparture = 60;
    return nextDeparture - currentMinute;
  }

  if (mode == 3) {
    int nextDeparture = ((currentMinute / 10) + 1) * 10;
    if (nextDeparture > 60) nextDeparture = 60;
    return nextDeparture - currentMinute;
  }

  if (mode == 4) {
    int nextDeparture = ((currentMinute / 20) + 1) * 20;
    if (nextDeparture > 60) nextDeparture = 60;
    return nextDeparture - currentMinute;
  }

  return 0;
}

bool isOperating(Time t, int mode) {
  if (mode == 1) return true;

  if (mode == 2) {
    if (t.hour >= 1 && t.hour <= 22) return true;
    if (t.hour == 23 && t.minute == 0) return true;
    return false;
  }

  if (mode == 3) {
    if (t.hour >= 6 && t.hour <= 22) return true;
    if (t.hour == 23 && t.minute == 0) return true;
    return false;
  }

  if (mode == 4) {
    if (t.hour >= 7 && t.hour <= 21) return true;
    if (t.hour == 22 && t.minute == 0) return true;
    return false;
  }

  return false;
}

Time addMinute(Time tt, double m) {
  int hours = tt.hour;
  int minutes = tt.minute;
  double seconds = tt.second;

  seconds += m * 60.0;

  if (seconds >= 60.0) {
    minutes += (int)(seconds / 60.0);
    seconds = fmod(seconds, 60.0);
  }

  if (minutes >= 60) {
    hours += minutes / 60;
    minutes = minutes % 60;
  }

  if (hours >= 24) {
    hours = hours % 24;
  }

  return Time(hours, minutes, seconds);
}

pair<vector<int>, double> dijkstra(int startNode, int endNode, Time initialTime,
                                   Time deadline, vector<PathEdge>& pathEdges) {
  int n = graph.size();
  vector<double> minCost(n, INF);
  vector<Time> arrivalTime(n, Time(24, 0, 0.0));
  minCost[startNode] = 0.0;
  arrivalTime[startNode] = initialTime;

  vector<int> parent(n, -1);
  map<int, PathEdge> parentEdge;
  map<int, int> parentMode;
  parentMode[startNode] = 1;

  priority_queue<pair<double, int>, vector<pair<double, int>>,
                 greater<pair<double, int>>>
      pq;
  pq.push({0.0, startNode});

  while (!pq.empty()) {
    double currentCost = pq.top().first;
    int id = pq.top().second;
    pq.pop();

    if (currentCost > minCost[id]) continue;

    for (const auto& edge : graph[id]) {
      int neighbor = edge.to;
      double edgeDist = edge.dist;
      int edgeMode = edge.mode;

      Time currentArrival = arrivalTime[id];

      if (!isOperating(currentArrival, edgeMode)) {
        continue;
      }

      int waitMinutes = 0;
      if (edgeMode != 1 && edgeMode != parentMode[id]) {
        waitMinutes = getWaitTime(currentArrival, edgeMode);
      }

      Time afterWait = addMinute(currentArrival, waitMinutes);

      double speed = getSpeed(edgeMode);
      double travelTimeMinutes = (edgeDist / speed) * 60.0;
      Time newArrival = addMinute(afterWait, travelTimeMinutes);

      if (newArrival > deadline) {
        continue;
      }

      double edgeCost = getCost(edgeDist, edgeMode);
      double newCost = minCost[id] + edgeCost;

      if (newCost < minCost[neighbor]) {
        parent[neighbor] = id;
        minCost[neighbor] = newCost;
        arrivalTime[neighbor] = newArrival;
        parentMode[neighbor] = edgeMode;
        parentEdge[neighbor] = {id, neighbor, edgeDist, edgeMode};
        pq.push({newCost, neighbor});
      }
    }
  }

  vector<int> path;
  if (minCost[endNode] >= INF) {
    return {path, INF};
  }

  int cur = endNode;
  while (cur != -1) {
    path.push_back(cur);
    cur = parent[cur];
  }
  reverse(path.begin(), path.end());

  for (size_t i = 0; i + 1 < path.size(); i++) {
    int from = path[i];
    int to = path[i + 1];
    if (parentEdge.count(to)) {
      pathEdges.push_back(parentEdge[to]);
    }
  }

  return {path, minCost[endNode]};
}

void load_roadmap(string filename) {
  ifstream file(filename);
  if (!file.is_open()) {
    cerr << "could not open file " << filename << endl;
    exit(1);
  }

  string line;
  while (getline(file, line)) {
    if (line.empty()) continue;

    stringstream ss(line);
    string token;
    vector<string> tokens;

    while (getline(ss, token, ',')) {
      tokens.push_back(token);
    }
    if (tokens.size() < 5) continue;

    vector<Node> roadPoints;
    for (int i = 1; i < tokens.size() - 2; i += 2) {
      double lon = stod(tokens[i]);
      double lat = stod(tokens[i + 1]);
      roadPoints.push_back({lon, lat});
    }

    if (roadPoints.empty()) continue;

    for (int k = 0; k < roadPoints.size() - 1; k++) {
      Node u = roadPoints[k];
      Node v = roadPoints[k + 1];

      int uID = getID(u);
      int vID = getID(v);
      double w = haversine(u, v);

      graph[uID].push_back({vID, w, 1});
      graph[vID].push_back({uID, w, 1});
    }
  }
}

void loadTransit(string filename, int modeID) {
  ifstream file(filename);
  if (!file.is_open()) {
    cerr << "could not open file " << filename << endl;
    exit(1);
  }

  string line;
  while (getline(file, line)) {
    if (line.empty()) continue;

    stringstream ss(line);
    string token;
    vector<string> tokens;

    while (getline(ss, token, ',')) {
      tokens.push_back(token);
    }
    if (tokens.size() < 5) continue;

    string startStationName = tokens[tokens.size() - 2];
    string endStationName = tokens[tokens.size() - 1];

    vector<Node> roadPoints;
    for (int i = 1; i < tokens.size() - 2; i += 2) {
      double lon = stod(tokens[i]);
      double lat = stod(tokens[i + 1]);
      roadPoints.push_back({lon, lat});
    }

    if (roadPoints.empty()) continue;

    int firstNodeID = getID(roadPoints.front());
    int lastNodeID = getID(roadPoints.back());
    idToStationName[firstNodeID] = startStationName;
    idToStationName[lastNodeID] = endStationName;

    double totalDistance = 0.0;
    for (int k = 0; k < roadPoints.size() - 1; k++) {
      totalDistance += haversine(roadPoints[k], roadPoints[k + 1]);
    }

    graph[firstNodeID].push_back({lastNodeID, totalDistance, modeID});
  }
}

int getNearestNodeID(Node target) {
  if (nodeToID.count(target)) {
    return nodeToID[target];
  }

  double minDist = INF;
  int nearestID = -1;

  for (const auto& p : nodeToID) {
    double dist = haversine(target, p.first);
    if (dist < minDist) {
      minDist = dist;
      nearestID = p.second;
    }
  }

  return nearestID;
}

void generateKML(const string& filename, Node source, Node destination,
                 const vector<int>& path) {
  ofstream kml(filename);
  kml << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
  kml << "<kml xmlns=\"http://earth.google.com/kml/2.1\">\n";
  kml << "<Document>\n";
  kml << "<Style "
         "id=\"redLine\"><LineStyle><color>ff0000ff</color><width>3</width></"
         "LineStyle></Style>\n";
  kml << "<Placemark><styleUrl>#redLine</styleUrl>\n";
  kml << "<LineString><coordinates>\n";

  kml << fixed << setprecision(6);
  kml << source.lon << "," << source.lat << ",0\n";

  for (int id : path) {
    Node p = idToNode[id];
    kml << p.lon << "," << p.lat << ",0\n";
  }

  kml << destination.lon << "," << destination.lat << ",0\n";

  kml << "</coordinates></LineString></Placemark>\n";
  kml << "</Document></kml>\n";
  kml.close();
}

void generateText(const string& filename, Node source, Node destination,
                  const vector<PathEdge>& pathEdges, double totalCost,
                  Time initialTime, Time deadline) {
  ofstream txt(filename);
  txt << fixed << setprecision(16);
  txt << "Problem no : 6\n";
  txt << "Minimum cost is " << totalCost << "৳ \n";
  txt << "Source:  (" << source.lon << ", " << source.lat << ")\n";
  txt << "Destination:  (" << destination.lon << ", " << destination.lat
      << ")\n";
  txt << "Starting time: " << initialTime.hour << ":" << setw(2) << setfill('0')
      << initialTime.minute << "\n";
  txt << "Deadline: " << deadline.hour << ":" << setw(2) << setfill('0')
      << deadline.minute << "\n";

  Time currentTime = initialTime;
  int previousMode = 1;

  for (int i = 0; i < pathEdges.size(); i++) {
    const auto& edge = pathEdges[i];
    double cost = getCost(edge.dist, edge.mode);
    Node fromNode = idToNode[edge.from];
    Node toNode = idToNode[edge.to];

    if (edge.mode != 1 && edge.mode != previousMode) {
      int waitTime = getWaitTime(currentTime, edge.mode);
      currentTime = addMinute(currentTime, waitTime);
    }

    txt << "Time: " << currentTime.hour << ":" << setw(2) << setfill('0')
        << currentTime.minute << ". ";
    txt << "Cost: " << cost << "৳ . ";

    if (edge.mode == 1) {
      txt << " Ride Car from ";
    } else if (edge.mode == 2) {
      txt << " Ride Metro from ";
    } else if (edge.mode == 3) {
      txt << " Ride Uttara Bus from ";
    } else if (edge.mode == 4) {
      txt << " Ride Bikolpo Bus from ";
    }

    if (idToStationName.count(edge.from)) {
      txt << idToStationName[edge.from];
    } else if (i == 0) {
      txt << " ";
    }
    txt << "(" << fromNode.lon << ", " << fromNode.lat << ") to ";

    if (idToStationName.count(edge.to)) {
      txt << idToStationName[edge.to] << " ";
    }
    txt << "(" << toNode.lon << ", " << toNode.lat << ")\n";

    double speed = getSpeed(edge.mode);
    double travelTimeMinutes = (edge.dist / speed) * 60.0;
    currentTime = addMinute(currentTime, travelTimeMinutes);

    previousMode = edge.mode;
  }

  txt << "Arrival time: " << currentTime.hour << ":" << setw(2) << setfill('0')
      << currentTime.minute << "\n";

  txt.close();
}

Time parseTime(const string& timeStr) {
  int hour, minute;
  char ampm[10];

  if (sscanf(timeStr.c_str(), "%d:%d %s", &hour, &minute, ampm) == 3) {
    string ampmStr = ampm;
    if (ampmStr == "PM" || ampmStr == "pm") {
      if (hour != 12) hour += 12;
    } else if (hour == 12) {
      hour = 0;
    }
  } else if (sscanf(timeStr.c_str(), "%d:%d", &hour, &minute) == 2) {
  }

  if (hour >= 24) hour -= 24;

  return Time(hour, minute, 0.0);
}

int main() {
  load_roadmap("../../Dataset/Roadmap-Dhaka.csv");
  loadTransit("../../Dataset/Routemap-DhakaMetroRail.csv", 2);
  loadTransit("../../Dataset/Routemap-UttaraBus.csv", 3);
  loadTransit("../../Dataset/Routemap-BikolpoBus.csv", 4);

  cout << "Enter -1 -1 to exit" << endl;

  int it = 1;

  while (true) {
    Node source, destination;
    cout << "\nEnter source coordinates (lon lat): ";
    cin >> source.lon >> source.lat;

    if (source.lon == -1 && source.lat == -1) {
      cout << "Exiting program..." << endl;
      break;
    }

    cout << "Enter destination coordinates (lon lat): ";
    cin >> destination.lon >> destination.lat;

    cout << "Enter starting time (e.g., '17:43' or '5:43 PM'): ";
    cin.ignore();
    string timeInput;
    getline(cin, timeInput);
    Time startTime = parseTime(timeInput);

    cout << "Enter deadline time (e.g., '20:12' or '8:12 PM'): ";
    string deadlineInput;
    getline(cin, deadlineInput);
    Time deadlineTime = parseTime(deadlineInput);

    int startID = getNearestNodeID(source);
    int endID = getNearestNodeID(destination);

    vector<int> shortestPath;
    vector<PathEdge> pathEdges;
    pair<vector<int>, double> result =
        dijkstra(startID, endID, startTime, deadlineTime, pathEdges);
    shortestPath = result.first;
    double totalCost = result.second;

    if (shortestPath.empty()) {
      cout << "No path found that reaches destination before deadline" << endl;
    } else {
      cout << "\n--- Route Found ---" << endl;
      cout << "Cheapest path found with " << shortestPath.size() << " steps."
           << endl;
      cout << "Total Cost : " << fixed << setprecision(2) << totalCost << "৳"
           << endl;

      string kmlFile = "Problem_6_it_" + to_string(it) + ".kml";
      string txtFile = "Problem_6_it_" + to_string(it) + ".txt";

      generateKML(kmlFile, source, destination, shortestPath);
      generateText(txtFile, source, destination, pathEdges, totalCost,
                   startTime, deadlineTime);

      cout << "Generated: " << kmlFile << "\n";
      cout << "Generated: " << txtFile << "\n";

      it++;
    }
  }

  cout << "\nCompleted " << (it - 1) << " test cases" << "\n";
  return 0;
}
