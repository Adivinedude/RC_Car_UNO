# Helper function to emulate 16-bit signed integer overflows on the ATMega328P
def to_int16(val):
    return (int(val) + 32768) % 65536 - 32768

class StatusFlags:
    def __init__(self):
        # Default to False to mirror C++ static array zero-initialization
        self.active = False
        self.explored = False
        self.consumed = 0  # 0 or 1 matching C++ bitfield usage

class MapData:
    class COORD:
        def __init__(self, x=0, y=0):
            self.x = to_int16(x)
            self.y = to_int16(y)

    class WAYPOINT(StatusFlags):
        def __init__(self, x=0, y=0):
            super().__init__()
            self.pos = MapData.COORD(x, y)
            # Input data coordinates start active
            self.active = True 

    class LINE_SEGMENT(StatusFlags):
        def __init__(self):
            super().__init__()
            self.begin = MapData.COORD()
            self.end = MapData.COORD()

    # Hardware memory configurations
    MAP_DATA_SIZE_POINT_LIST = 18
    MAP_DATA_SIZE_OBJECT_LIST = 5

    @classmethod
    def reset(cls):
        cls.point_list = [cls.WAYPOINT() for _ in range(cls.MAP_DATA_SIZE_POINT_LIST)]
        cls.object_list = [cls.LINE_SEGMENT() for _ in range(cls.MAP_DATA_SIZE_OBJECT_LIST)]

# Initialize static lists safely outside the class block
MapData.point_list = [MapData.WAYPOINT() for _ in range(MapData.MAP_DATA_SIZE_POINT_LIST)]
MapData.object_list = [MapData.LINE_SEGMENT() for _ in range(MapData.MAP_DATA_SIZE_OBJECT_LIST)]


class cRansac:
    p_sq_thresh = 0
    p_state = 0
    
    p_i = 0
    p_j = 0
    p_k = 0

    p_best_obj_idx = 0
    p_min_obj_dSq = 0x7FFFFFFF
    p_best_extA = False
    p_best_extB = False

    p_best_p1_idx = 0
    p_best_p2_idx = 0
    p_max_inliers = 0

    @classmethod
    def Setup(cls, distance_threshold):
        cls.p_sq_thresh = int(distance_threshold) * int(distance_threshold)
        cls.p_state = 0
        cls.p_i = 0
        cls.p_j = 0
        cls.p_k = 0
        cls.p_best_obj_idx = 0
        cls.p_min_obj_dSq = 0x7FFFFFFF
        cls.p_best_extA = False
        cls.p_best_extB = False
        cls.p_best_p1_idx = 0
        cls.p_best_p2_idx = 0
        cls.p_max_inliers = 0

    @classmethod
    def startProcessing(cls):
        if cls.p_state != 0:
            return False
        cls.p_state = 1
        return True

    @classmethod
    def getState(cls):
        return cls.p_state

    @classmethod
    def distSq(cls, p1, p2):
        dx = int(p2.x) - int(p1.x)
        dy = int(p2.y) - int(p1.y)
        return (dx * dx) + (dy * dy)

    @classmethod
    def pointToSegmentDistSq(cls, p, a, b):
        extA = False
        extB = False
        ab_x = int(b.x) - int(a.x)
        ab_y = int(b.y) - int(a.y)
        ab_len_sq = (ab_x * ab_x) + (ab_y * ab_y)

        if ab_len_sq == 0:
            return cls.distSq(p, a), extA, extB

        ap_x = int(p.x) - int(a.x)
        ap_y = int(p.y) - int(a.y)
        dot = (ap_x * ab_x) + (ap_y * ab_y)

        if dot < 0:
            extA = True
            return cls.distSq(p, a), extA, extB
        elif dot > ab_len_sq:
            extB = True
            return cls.distSq(p, b), extA, extB

        cross = (ab_x * ap_y) - (ab_y * ap_x)
        return (cross * cross) // ab_len_sq, extA, extB

    @classmethod
    def isCollinear(cls, s1, s2):
        v1_x = int(s1.end.x) - int(s1.begin.x)
        v1_y = int(s1.end.y) - int(s1.begin.y)
        v2_x = int(s2.end.x) - int(s2.begin.x)
        v2_y = int(s2.end.y) - int(s2.begin.y)
        cross_lines = (v1_x * v2_y) - (v1_y * v2_x)

        if (cross_lines * cross_lines) > cls.p_sq_thresh:
            return False
            
        v3_x = int(s2.begin.x) - int(s1.begin.x)
        v3_y = int(s2.begin.y) - int(s1.begin.y)
        cross_track = (v1_x * v3_y) - (v1_y * v3_x)

        return (cross_track * cross_track) <= cls.p_sq_thresh

    @classmethod
    def findMaxSpan(cls, s1, s2):
        candidates = [s1.begin, s1.end, s2.begin, s2.end]
        max_i = 0
        max_j = 1
        max_d_sq = -1
        for i in range(4):
            for j in range(i + 1, 4):
                d_sq = cls.distSq(candidates[i], candidates[j])
                if d_sq > max_d_sq:
                    max_d_sq = d_sq
                    max_i = i
                    max_j = j
        merged = MapData.LINE_SEGMENT()
        merged.begin = candidates[max_i]
        merged.end = candidates[max_j]
        merged.active = True
        return merged

    @classmethod
    def loop(cls):
        if cls.p_state == 0:
            return 0

        elif cls.p_state == 1:
            cls.p_max_inliers = 0
            for i in range(MapData.MAP_DATA_SIZE_POINT_LIST):
                MapData.point_list[i].consumed = 0
            cls.p_i = 0
            cls.p_j = 0
            cls.p_min_obj_dSq = 0x7FFFFFFF
            cls.p_state = 2
            return 0

        elif cls.p_state == 2:
            while cls.p_i < MapData.MAP_DATA_SIZE_POINT_LIST and not MapData.point_list[cls.p_i].active:
                cls.p_i += 1
                cls.p_j = 0
                cls.p_min_obj_dSq = 0x7FFFFFFF

            if cls.p_i >= MapData.MAP_DATA_SIZE_POINT_LIST:
                cls.p_i = 0
                cls.p_k = 1
                cls.p_state = 3
                return 0

            if MapData.object_list[cls.p_j].active:
                dSq, extA, extB = cls.pointToSegmentDistSq(
                    MapData.point_list[cls.p_i].pos,
                    MapData.object_list[cls.p_j].begin,
                    MapData.object_list[cls.p_j].end
                )
                if dSq <= cls.p_sq_thresh and dSq < cls.p_min_obj_dSq:
                    cls.p_min_obj_dSq = dSq
                    cls.p_best_obj_idx = cls.p_j
                    cls.p_best_extA = extA
                    cls.p_best_extB = extB

            cls.p_j += 1
            if cls.p_j >= MapData.MAP_DATA_SIZE_OBJECT_LIST:
                if cls.p_min_obj_dSq <= cls.p_sq_thresh:
                    MapData.point_list[cls.p_i].consumed = 1
                    if cls.p_best_extA:
                        MapData.object_list[cls.p_best_obj_idx].begin = MapData.point_list[cls.p_i].pos
                    elif cls.p_best_extB:
                        MapData.object_list[cls.p_best_obj_idx].end = MapData.point_list[cls.p_i].pos

                cls.p_j = 0
                cls.p_min_obj_dSq = 0x7FFFFFFF
                cls.p_i += 1
            return 0

        elif cls.p_state == 3:
            while cls.p_i < MapData.MAP_DATA_SIZE_POINT_LIST:
                if MapData.point_list[cls.p_i].active and not MapData.point_list[cls.p_i].consumed:
                    break
                cls.p_i += 1
                cls.p_k = cls.p_i + 1

            if cls.p_i >= MapData.MAP_DATA_SIZE_POINT_LIST or cls.p_k >= MapData.MAP_DATA_SIZE_POINT_LIST:
                cls.p_state = 4
                return 0

            if MapData.point_list[cls.p_k].active and not MapData.point_list[cls.p_k].consumed:
                current_inliers = 0
                for m in range(MapData.MAP_DATA_SIZE_POINT_LIST):
                    if not MapData.point_list[m].active or MapData.point_list[m].consumed:
                        continue
                    dSq, _, _ = cls.pointToSegmentDistSq(
                        MapData.point_list[m].pos,
                        MapData.point_list[cls.p_i].pos,
                        MapData.point_list[cls.p_k].pos
                    )
                    if dSq <= cls.p_sq_thresh:
                        current_inliers += 1

                if current_inliers > cls.p_max_inliers:
                    cls.p_max_inliers = current_inliers
                    cls.p_best_p1_idx = cls.p_i
                    cls.p_best_p2_idx = cls.p_k

            cls.p_k += 1
            if cls.p_k >= MapData.MAP_DATA_SIZE_POINT_LIST:
                cls.p_i += 1
                cls.p_k = cls.p_i + 1
            return 0

        elif cls.p_state == 4:
            if cls.p_max_inliers >= 2:
                new_seg = MapData.LINE_SEGMENT()
                new_seg.begin = MapData.point_list[cls.p_best_p1_idx].pos
                new_seg.end = MapData.point_list[cls.p_best_p2_idx].pos
                new_seg.active = True

                merged = False
                for j in range(MapData.MAP_DATA_SIZE_OBJECT_LIST):
                    obj = MapData.object_list[j]
                    if not obj.active:
                        continue

                    d_begin, _, _ = cls.pointToSegmentDistSq(new_seg.begin, obj.begin, obj.end)
                    d_end, _, _ = cls.pointToSegmentDistSq(new_seg.end, obj.begin, obj.end)

                    if (d_begin <= cls.p_sq_thresh or d_end <= cls.p_sq_thresh) and cls.isCollinear(obj, new_seg):
                        MapData.object_list[j] = cls.findMaxSpan(obj, new_seg)
                        merged = True
                        break

                if not merged:
                    for j in range(MapData.MAP_DATA_SIZE_OBJECT_LIST):
                        if not MapData.object_list[j].active:
                            MapData.object_list[j] = new_seg
                            break

            cls.p_state = 0
            return 0
            
        else:
            cls.p_state = 0
            return 0
