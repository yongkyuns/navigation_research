import com.bmwcarit.barefoot.matcher.Matcher;
import com.bmwcarit.barefoot.matcher.MatcherCandidate;
import com.bmwcarit.barefoot.matcher.MatcherKState;
import com.bmwcarit.barefoot.matcher.MatcherSample;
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
import org.slf4j.LoggerFactory;
import ch.qos.logback.classic.Level;
import ch.qos.logback.classic.Logger;

import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.Iterator;
import java.util.List;
import java.util.Map;
import java.util.Set;

/** One observation per request, with the full frozen directed graph loaded once. */
public class BarefootFusion {
    private final Geography geography = new Geography();
    private final RoadMap map = new RoadMap();
    private final Map<Long, String> identities = new HashMap<>();
    private final Matcher matcher;
    // Online filtering needs only the most recent frontier, not a whole trace.
    private final MatcherKState state = new MatcherKState(0, 0);
    private final double lat, lon;
    private double previousEpoch = Double.NEGATIVE_INFINITY;
    private double previousPublication = Double.NEGATIVE_INFINITY;

    // Dijkstra, Path and Minset use this iterator. Endpoint adjacency alone
    // would silently add U-turns and forbidden turns to the frozen graph.
    private static final class DirectedRoad extends Road {
        private final List<Road> allowed = new ArrayList<>();
        DirectedRoad(BaseRoad base) { super(base, Heading.forward); }
        @Override public Iterator<Road> successors() { return allowed.iterator(); }
    }

    private Point point(JSONArray en) throws Exception {
        double e = en.getDouble(0), n = en.getDouble(1);
        GeodesicData ll = Geodesic.WGS84.Direct(lat, lon,
                Math.toDegrees(Math.atan2(e, n)), Math.hypot(e, n));
        return new Point(ll.lon2, ll.lat2);
    }

    // Barefoot 0.1.5 map/tools/road-types.json defaults for the frozen classes.
    private static float[] roadType(String highway) {
        switch (highway) {
            case "motorway": return new float[]{101, 0.9f, 130};
            case "motorway_link": return new float[]{102, 1.1f, 80};
            case "primary": return new float[]{106, 1.2f, 110};
            case "primary_link": return new float[]{107, 1.3f, 80};
            case "secondary": return new float[]{108, 1.4f, 80};
            case "secondary_link": return new float[]{109, 1.5f, 60};
            case "tertiary": return new float[]{110, 1.6f, 60};
            case "tertiary_link": return new float[]{111, 1.7f, 40};
            case "residential": return new float[]{112, 2.5f, 50};
            case "service": return new float[]{114, 5, 50};
            case "unclassified": return new float[]{117, 3, 50};
            default: throw new IllegalArgumentException("Unsupported road class: " + highway);
        }
    }

    private BarefootFusion(JSONObject init) throws Exception {
        JSONObject graph = init.getJSONObject("graph");
        JSONArray origin = graph.getJSONArray("origin_lla_deg_m");
        lat = origin.getDouble(0);
        lon = origin.getDouble(1);
        JSONArray edges = graph.getJSONArray("edges");
        Map<String, DirectedRoad> byName = new HashMap<>();
        for (int i = 0; i < edges.length(); i++) {
            JSONObject edge = edges.getJSONObject(i);
            String name = edge.getString("id");
            JSONArray points = edge.getJSONArray("points_enu_m");
            Polyline line = new Polyline();
            line.startPath(point(points.getJSONArray(0)));
            double length = 0;
            for (int j = 1; j < points.length(); j++) {
                JSONArray a = points.getJSONArray(j - 1), b = points.getJSONArray(j);
                length += Math.hypot(b.getDouble(0) - a.getDouble(0), b.getDouble(1) - a.getDouble(1));
                line.lineTo(point(b));
            }
            double geodesicLength = geography.length(line);
            if (Math.abs(length - geodesicLength) > Math.max(0.001, length * 1e-5)) {
                throw new IllegalArgumentException("Projection changed road length: " + name);
            }
            float[] type = roadType(edge.getString("highway"));
            BaseRoad base = new BaseRoad(i + 1, edge.getLong("start_node_id"),
                    edge.getLong("end_node_id"), edge.getLong("source_way_id"), true,
                    (short) type[0], type[1], type[2], type[2], (float) geodesicLength, line);
            DirectedRoad road = new DirectedRoad(base);
            if (byName.put(name, road) != null) throw new IllegalArgumentException("Duplicate road " + name);
            identities.put(road.id(), name);
            map.add(road);
        }
        for (int i = 0; i < edges.length(); i++) {
            JSONObject edge = edges.getJSONObject(i);
            DirectedRoad road = byName.get(edge.getString("id"));
            JSONArray successors = edge.getJSONArray("successors");
            for (int j = 0; j < successors.length(); j++) {
                DirectedRoad next = byName.get(successors.getString(j));
                if (next == null || road.target() != next.source() || road.allowed.contains(next)) {
                    throw new IllegalArgumentException("Invalid successor on " + edge.getString("id"));
                }
                road.allowed.add(next);
            }
        }
        map.construct();
        if (map.size() != edges.length()) throw new IllegalStateException("Road count differs");
        matcher = new Matcher(map, new Dijkstra<Road, RoadPoint>(), new TimePriority(), geography);
        matcher.setSigma(init.getDouble("sigma_m"));
        matcher.setMaxRadius(init.getDouble("radius_m"));
    }

    private JSONObject accept(JSONObject obs) throws Exception {
        double epoch = obs.getDouble("epoch_s"), published = obs.getDouble("published_s");
        if (!(epoch > previousEpoch && published >= previousPublication && published >= epoch)) {
            throw new IllegalArgumentException("Noncausal sample order");
        }
        previousEpoch = epoch;
        previousPublication = published;
        MatcherSample sample = new MatcherSample(Math.round(epoch * 1000), point(obs.getJSONArray("position_en_m")));
        Set<MatcherCandidate> vector = matcher.execute(state.vector(), state.sample(), sample);
        state.update(vector, sample);
        MatcherCandidate selected = vector.isEmpty() ? null : state.estimate();
        String id = selected == null ? null : identities.get(selected.point().edge().id());
        if (selected != null && id == null) throw new IllegalStateException("Unknown selected road");
        JSONObject output = new JSONObject();
        output.put("epoch_s", epoch);
        output.put("selected_edge_id", id == null ? JSONObject.NULL : id);
        output.put("candidate_count", vector.size());
        return output;
    }

    public static void main(String[] args) throws Exception {
        System.setProperty("logback.configurationFile",
                BarefootFusion.class.getResource("/barefoot-logback.xml").toExternalForm());
        ((Logger) LoggerFactory.getLogger(Logger.ROOT_LOGGER_NAME)).setLevel(Level.ERROR);
        StaticScheduler.reset(1, 10000);
        try (BufferedReader stream = new BufferedReader(new InputStreamReader(System.in, StandardCharsets.UTF_8))) {
            String init = stream.readLine();
            if (init == null) throw new IllegalArgumentException("Missing graph");
            BarefootFusion fusion = new BarefootFusion(new JSONObject(init));
            System.out.println(new JSONObject().put("ready", fusion.map.size()));
            String line;
            while ((line = stream.readLine()) != null) {
                System.out.println(fusion.accept(new JSONObject(line)));
            }
        } finally {
            StaticScheduler.stop();
        }
    }
}
