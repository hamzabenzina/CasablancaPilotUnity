// Casablanca 1:1 pilot - A* over the generated TrafficPoint graph (Unity 2022.3.62f2, C# 9, no PriorityQueue).
//
// Graph contract (confirmed fields only):
//   outgoing adjacency of a node = node.nextPoints + node.gpsPoints (object references to TrafficPoint components)
//   edge cost                    = 3D Euclidean distance between the two node Transform positions (metres)
//   heuristic                    = 3D Euclidean distance to the goal (admissible on a flat road, y = 0)
//   open-set order               = SortedSet with (f asc, h asc, node index asc, insertion seq asc)
//                                  -> mirrors scripts/pilot_astar.py (f, h, node) used for the Python cross-check.
// A* with useHeuristic=false is the Dijkstra reference used to cross-check the A* cost.
using System;
using System.Collections.Generic;
using UnityEngine;

namespace CasablancaPilot
{
    public class PilotPathResult
    {
        public bool found;
        public double cost;
        public int iterations;
        public int nextEdges;
        public int gpsEdges;
        public List<int> path = new List<int>();
        public List<string> via = new List<string>();
    }

    public static class PilotPathfinderAStar
    {
        private struct OpenEntry
        {
            public double f;
            public double h;
            public int node;
            public long seq;
        }

        private sealed class OpenComparer : IComparer<OpenEntry>
        {
            public int Compare(OpenEntry a, OpenEntry b)
            {
                int c = a.f.CompareTo(b.f);
                if (c != 0) return c;
                c = a.h.CompareTo(b.h);
                if (c != 0) return c;
                c = a.node.CompareTo(b.node);
                if (c != 0) return c;
                return a.seq.CompareTo(b.seq);
            }
        }

        public static PilotPathResult Search(PilotNetwork network, int start, int goal, bool useHeuristic)
        {
            PilotPathResult result = new PilotPathResult();
            if (network == null || network.nodes == null) return result;
            List<TrafficPoint> nodes = network.nodes;
            int n = nodes.Count;
            if (start < 0 || goal < 0 || start >= n || goal >= n) return result;
            for (int i = 0; i < n; i++)
            {
                if (nodes[i] == null) return result;
            }

            Vector3[] pos = new Vector3[n];
            for (int i = 0; i < n; i++) pos[i] = nodes[i].transform.position;

            double[] g = new double[n];
            int[] parent = new int[n];
            string[] parentKind = new string[n];
            bool[] closed = new bool[n];
            for (int i = 0; i < n; i++)
            {
                g[i] = double.PositiveInfinity;
                parent[i] = -1;
                parentKind[i] = null;
                closed[i] = false;
            }

            SortedSet<OpenEntry> open = new SortedSet<OpenEntry>(new OpenComparer());
            long seq = 0;
            g[start] = 0.0;
            double h0 = useHeuristic ? (double)Vector3.Distance(pos[start], pos[goal]) : 0.0;
            open.Add(new OpenEntry { f = h0, h = h0, node = start, seq = seq++ });

            int iterations = 0;
            bool found = false;
            while (open.Count > 0)
            {
                OpenEntry cur = open.Min;
                open.Remove(cur);
                int u = cur.node;
                if (closed[u]) continue;
                double hu = useHeuristic ? (double)Vector3.Distance(pos[u], pos[goal]) : 0.0;
                if (cur.f > g[u] + hu + 1e-9) continue;      // stale entry (same rule as pilot_astar.py)

                iterations++;
                if (u == goal)
                {
                    found = true;
                    break;
                }
                closed[u] = true;

                TrafficPoint tp = nodes[u];
                // nextPoints first, then gpsPoints - the only two adjacency lists of the confirmed schema.
                for (int list = 0; list < 2; list++)
                {
                    List<TrafficPoint> adj = list == 0 ? tp.nextPoints : tp.gpsPoints;
                    if (adj == null) continue;
                    for (int k = 0; k < adj.Count; k++)
                    {
                        TrafficPoint target = adj[k];
                        int v = network.IndexOf(target);
                        if (v < 0 || v == u || closed[v]) continue;
                        double w = (double)Vector3.Distance(pos[u], pos[v]);
                        double ng = g[u] + w;
                        if (ng + 1e-12 < g[v])
                        {
                            g[v] = ng;
                            parent[v] = u;
                            parentKind[v] = list == 0 ? "next" : "gps";
                            double hv = useHeuristic ? (double)Vector3.Distance(pos[v], pos[goal]) : 0.0;
                            open.Add(new OpenEntry { f = ng + hv, h = hv, node = v, seq = seq++ });
                        }
                    }
                }
            }

            result.iterations = iterations;
            if (!found)
            {
                result.found = false;
                result.cost = double.PositiveInfinity;
                return result;
            }

            List<int> rev = new List<int>();
            List<string> revVia = new List<string>();
            int c = goal;
            int guard = 0;
            while (c != -1 && guard <= n)
            {
                rev.Add(c);
                if (parent[c] != -1) revVia.Add(parentKind[c] == null ? "next" : parentKind[c]);
                c = parent[c];
                guard++;
            }
            rev.Reverse();
            revVia.Reverse();
            result.found = rev.Count > 0 && rev[0] == start;
            result.path = rev;
            result.via = revVia;
            result.cost = g[goal];
            for (int i = 0; i < revVia.Count; i++)
            {
                if (revVia[i] == "gps") result.gpsEdges++; else result.nextEdges++;
            }
            return result;
        }

        // Reference shortest-path cost with the same costs and no heuristic (Dijkstra).
        public static double DijkstraCost(PilotNetwork network, int start, int goal)
        {
            PilotPathResult r = Search(network, start, goal, false);
            return r.found ? r.cost : double.PositiveInfinity;
        }

        // True when every consecutive pair in the path is an outgoing neighbour of the previous node.
        public static bool PathIsContiguous(PilotNetwork network, List<int> path)
        {
            if (network == null || path == null || path.Count == 0) return false;
            for (int i = 0; i < path.Count - 1; i++)
            {
                int u = path[i];
                int v = path[i + 1];
                if (u < 0 || v < 0 || u >= network.nodes.Count || v >= network.nodes.Count) return false;
                TrafficPoint a = network.nodes[u];
                TrafficPoint b = network.nodes[v];
                if (a == null || b == null) return false;
                bool ok = false;
                if (a.nextPoints != null && a.nextPoints.Contains(b)) ok = true;
                if (a.gpsPoints != null && a.gpsPoints.Contains(b)) ok = true;
                if (!ok) return false;
            }
            return true;
        }
    }
}
