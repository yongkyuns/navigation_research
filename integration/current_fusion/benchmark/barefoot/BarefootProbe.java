import com.bmwcarit.barefoot.matcher.Matcher;
import com.bmwcarit.barefoot.matcher.MatcherCandidate;
import com.bmwcarit.barefoot.matcher.MatcherKState;
import com.bmwcarit.barefoot.matcher.MatcherSample;
import com.bmwcarit.barefoot.matcher.Minset;
import com.bmwcarit.barefoot.road.BaseRoad;
import com.bmwcarit.barefoot.road.Heading;
import com.bmwcarit.barefoot.roadmap.Road;
import com.bmwcarit.barefoot.roadmap.RoadMap;
import com.bmwcarit.barefoot.roadmap.RoadPoint;
import com.bmwcarit.barefoot.roadmap.TimePriority;
import com.bmwcarit.barefoot.scheduler.StaticScheduler;
import com.bmwcarit.barefoot.spatial.Geography;
import com.bmwcarit.barefoot.topology.Dijkstra;
import com.esri.core.geometry.Point;
import com.esri.core.geometry.Polyline;
import net.sf.geographiclib.Geodesic;
import net.sf.geographiclib.GeodesicData;
import org.json.JSONArray;
import org.json.JSONObject;

import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.Iterator;
import java.util.List;
import java.util.Map;
import java.util.Set;

/** Adapter for the eight authored fixtures; Barefoot implements all matching. */
public class BarefootProbe {
    private final Geography geography = new Geography();
    private final RoadMap map = new RoadMap();
    private final Map<Long, String> identities = new HashMap<>();
    private final double lat, lon;

    private Point point(JSONArray en) throws Exception {
        double e = en.getDouble(0), n = en.getDouble(1);
        GeodesicData ll = Geodesic.WGS84.Direct(lat, lon,
                Math.toDegrees(Math.atan2(e, n)), Math.hypot(e, n));
        return new Point(ll.lon2, ll.lat2);
    }

    private BarefootProbe(JSONObject graph) throws Exception {
        JSONArray origin = graph.getJSONArray("origin_lla_deg_m");
        lat = origin.getDouble(0);
        lon = origin.getDouble(1);
        JSONArray edges = graph.getJSONArray("edges");
        Map<String, Set<String>> expected = new HashMap<>();
        for (int i = 0; i < edges.length(); i++) {
            JSONObject edge = edges.getJSONObject(i);
            long id = i + 1;
            String name = edge.getString("id");
            if (!edge.getString("highway").equals("residential") || expected.containsKey(name)) {
                throw new IllegalArgumentException("Expected unique authored residential edges");
            }
            JSONArray points = edge.getJSONArray("points_enu_m");
            Polyline line = new Polyline();
            line.startPath(point(points.getJSONArray(0)));
            double length = 0;
            for (int j = 1; j < points.length(); j++) {
                JSONArray a = points.getJSONArray(j - 1), b = points.getJSONArray(j);
                length += Math.hypot(b.getDouble(0) - a.getDouble(0), b.getDouble(1) - a.getDouble(1));
                line.lineTo(point(b));
            }
            double projectedLength = geography.length(line);
            if (Math.abs(length - projectedLength) > 0.001) {
                throw new IllegalArgumentException("Projection changed road length by more than 1 mm");
            }
            // Upstream road-types.json residential defaults. Each fixture edge is directed.
            BaseRoad base = new BaseRoad(id, edge.getLong("start_node_id"),
                    edge.getLong("end_node_id"), id, true, (short) 112, 2.5f,
                    50, 50, (float) projectedLength, line);
            Road road = new Road(base, Heading.forward);
            map.add(road);
            identities.put(road.id(), name);
            Set<String> successors = new HashSet<>();
            JSONArray declared = edge.getJSONArray("successors");
            for (int j = 0; j < declared.length(); j++) {
                successors.add(declared.getString(j));
            }
            expected.put(name, successors);
        }
        map.construct();
        if (map.size() != edges.length()) {
            throw new IllegalStateException("Road count differs from fixture");
        }
        for (Iterator<Road> roads = map.edges(); roads.hasNext();) {
            Road road = roads.next();
            Set<String> actual = new HashSet<>();
            for (Iterator<Road> next = road.successors(); next.hasNext();) {
                actual.add(identities.get(next.next().id()));
            }
            if (!actual.equals(expected.get(identities.get(road.id())))) {
                throw new IllegalStateException("Barefoot topology differs from fixture");
            }
        }
    }

    private List<MatcherSample> samples(JSONArray observations) throws Exception {
        List<MatcherSample> result = new ArrayList<>();
        for (int i = 0; i < observations.length(); i++) {
            JSONObject obs = observations.getJSONObject(i);
            result.add(new MatcherSample(Math.round(obs.getDouble("epoch_s") * 1000),
                    point(obs.getJSONArray("position_en_m"))));
        }
        return result;
    }

    private JSONObject selected(MatcherCandidate candidate) throws Exception {
        JSONObject result = new JSONObject();
        result.put("road_edge_id", candidate == null ? JSONObject.NULL
                : identities.get(candidate.point().edge().id()));
        result.put("status", candidate == null ? "no_current_candidate" : "matched");
        if (candidate != null && result.isNull("road_edge_id")) {
            throw new IllegalStateException("Unknown selected road");
        }
        return result;
    }

    private JSONArray online(Matcher matcher, List<MatcherSample> samples) throws Exception {
        MatcherKState state = new MatcherKState();
        JSONArray result = new JSONArray();
        for (MatcherSample sample : samples) {
            Set<MatcherCandidate> vector = matcher.execute(state.vector(), state.sample(), sample);
            state.update(vector, sample);
            // KState ignores empty updates, so its old estimate is not a fresh match.
            JSONObject row = selected(vector.isEmpty() ? null : state.estimate());
            row.put("candidate_count", vector.size());
            if (vector.isEmpty()) {
                Set<RoadPoint> nearby = map.spatial().radius(sample.point(), matcher.getMaxRadius());
                row.put("spatial_candidates_before_minset", nearby.size());
                row.put("minimized_candidates", Minset.minimize(nearby).size());
            }
            result.put(row);
        }
        return result;
    }

    private JSONArray offline(Matcher matcher, List<MatcherSample> samples) throws Exception {
        MatcherKState state = matcher.mmatch(new ArrayList<>(samples), 0, 0);
        List<MatcherCandidate> sequence = state.sequence();
        List<MatcherSample> retained = state.samples();
        if (sequence == null ? !retained.isEmpty() : sequence.size() != retained.size()) {
            throw new IllegalStateException("Barefoot path/sample alignment failed");
        }
        Map<Long, MatcherCandidate> byTime = new HashMap<>();
        for (int i = 0; i < retained.size(); i++) {
            byTime.put(retained.get(i).time(), sequence.get(i));
        }
        JSONArray result = new JSONArray();
        for (MatcherSample sample : samples) {
            result.put(selected(byTime.get(sample.time())));
        }
        return result;
    }

    private JSONObject run(JSONObject input) throws Exception {
        List<MatcherSample> full = samples(input.getJSONArray("observations"));
        List<MatcherSample> changed = samples(input.getJSONArray("changed"));
        Matcher matcher = new Matcher(map, new Dijkstra<Road, RoadPoint>(),
                new TimePriority(), geography);
        matcher.setSigma(input.getDouble("sigma_m"));
        matcher.setMaxRadius(input.getDouble("radius_m"));
        JSONObject result = new JSONObject();
        result.put("online", online(matcher, full));
        result.put("offline", offline(matcher, full));
        result.put("prefix", online(matcher, full.subList(0, full.size() / 2)));
        result.put("changed", online(matcher, changed));
        return result;
    }

    public static void main(String[] args) throws Exception {
        StaticScheduler.reset(1, 10000);
        try {
            JSONObject input = new JSONObject(new String(Files.readAllBytes(Paths.get(args[0])),
                    StandardCharsets.UTF_8));
            JSONObject result = new JSONObject();
            Iterator<?> keys = input.keys();
            while (keys.hasNext()) {
                String key = (String) keys.next();
                JSONObject run = input.getJSONObject(key);
                result.put(key, new BarefootProbe(run.getJSONObject("graph")).run(run));
            }
            Files.write(Paths.get(args[1]), result.toString().getBytes(StandardCharsets.UTF_8));
        } finally {
            StaticScheduler.stop();
        }
    }
}
