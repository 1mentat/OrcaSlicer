#include <cassert>
#include <cstdint>
#include <limits>
#include <memory>
#include <cstdio>
#include <new>
#include <istream>
// fseeko/ftello are POSIX and declared by <stdio.h>, not <cstdio>.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <boost/log/trivial.hpp>
#include <boost/nowide/cstdio.hpp>
#include <string>
#include <vector>
#include <utility>

#ifndef _WIN32
#include <sys/types.h>
#endif

#include "objparser.hpp"

#include "libslic3r/LocalesUtils.hpp"

namespace ObjParser {
#define EATWS()  while (*line == ' ' || *line == '\t') ++line
static bool obj_parseline(const char *line, ObjData &data)
{
	if (*line == 0)
		return true;
    assert(Slic3r::is_decimal_separator_point());
	// Ignore whitespaces at the beginning of the line.
	//FIXME is this a good idea?
	EATWS();

	char c1 = *line ++;
	switch (c1) {
	case '#':
		// Comment, ignore the rest of the line.
		break;
	case 'v':
	{
		// Parse vertex geometry (position, normal, texture coordinates)
		char c2 = *line ++;
		switch (c2) {
		case 't':
		{
			// vt - vertex texture parameter
			// u v [w], w == 0 (or w == 1)
			char c2 = *line ++;
			if (c2 != ' ' && c2 != '\t')
				return false;
			EATWS();
			char *endptr = 0;
			double u = Slic3r::strtod_decimal_point(line, &endptr);
			if (endptr == 0 || (*endptr != ' ' && *endptr != '\t'))
				return false;
			line = endptr;
			EATWS();
			double v = 0;
			if (*line != 0) {
				v = Slic3r::strtod_decimal_point(line, &endptr);
				if (endptr == 0 || (*endptr != ' ' && *endptr != '\t' && *endptr != 0))
					return false;
				line = endptr;
				EATWS();
			}
			// The optional w is accepted but not stored: only u and v are used.
			if (*line != 0) {
				Slic3r::strtod_decimal_point(line, &endptr);
				if (endptr == 0 || (*endptr != ' ' && *endptr != '\t' && *endptr != 0))
					return false;
				line = endptr;
				EATWS();
			}
			if (*line != 0)
				return false;
			data.textureCoordinates.push_back((float)u);
			data.textureCoordinates.push_back((float)v);
			break;
		}
		case 'n':
		{
			// vn - vertex normal
			// x y z
			char c2 = *line ++;
			if (c2 != ' ' && c2 != '\t')
				return false;
			EATWS();
			char *endptr = 0;
			double x = Slic3r::strtod_decimal_point(line, &endptr);
			if (endptr == 0 || (*endptr != ' ' && *endptr != '\t'))
				return false;
			line = endptr;
			EATWS();
			double y = Slic3r::strtod_decimal_point(line, &endptr);
			if (endptr == 0 || (*endptr != ' ' && *endptr != '\t'))
				return false;
			line = endptr;
			EATWS();
			double z = Slic3r::strtod_decimal_point(line, &endptr);
			if (endptr == 0 || (*endptr != ' ' && *endptr != '\t' && *endptr != 0))
				return false;
			line = endptr;
			EATWS();
			if (*line != 0)
				return false;
			data.normals.push_back((float)x);
			data.normals.push_back((float)y);
			data.normals.push_back((float)z);
			break;
		}
		case 'p':
		{
			// vp - vertex parameter
			char c2 = *line ++;
			if (c2 != ' ' && c2 != '\t')
				return false;
			EATWS();
			char *endptr = 0;
			double u = Slic3r::strtod_decimal_point(line, &endptr);
			if (endptr == 0 || (*endptr != ' ' && *endptr != '\t' && *endptr != 0))
				return false;
			line = endptr;
			EATWS();
			double v = Slic3r::strtod_decimal_point(line, &endptr);
			if (endptr == 0 || (*endptr != ' ' && *endptr != '\t' && *endptr != 0))
				return false;
			line = endptr;
			EATWS();
			double w = 0;
			if (*line != 0) {
				w = Slic3r::strtod_decimal_point(line, &endptr);
				if (endptr == 0 || (*endptr != ' ' && *endptr != '\t' && *endptr != 0))
					return false;
				line = endptr;
				EATWS();
			}
			if (*line != 0)
				return false;
			data.parameters.push_back((float)u);
			data.parameters.push_back((float)v);
			data.parameters.push_back((float)w);
			break;
		}
		default:
		{
			// v - vertex geometry
			if (c2 != ' ' && c2 != '\t')
				return false;
			EATWS();
			char *endptr = 0;
			double x = Slic3r::strtod_decimal_point(line, &endptr);
			if (endptr == 0 || (*endptr != ' ' && *endptr != '\t'))
				return false;
			line = endptr;
			EATWS();
			double y = Slic3r::strtod_decimal_point(line, &endptr);
			if (endptr == 0 || (*endptr != ' ' && *endptr != '\t'))
				return false;
			line = endptr;
			EATWS();
			double z = Slic3r::strtod_decimal_point(line, &endptr);
			if (endptr == 0 || (*endptr != ' ' && *endptr != '\t' && *endptr != 0))
				return false;
			line = endptr;
			EATWS();
            double color_x = 0.0, color_y = 0.0, color_z = 0.0, color_w = 0.0;//undefine color
            if (*line != 0) {
                if (!data.has_vertex_color) {
                    data.has_vertex_color = true;
                }
                color_x = Slic3r::strtod_decimal_point(line, &endptr);
                if (endptr == 0 || (*endptr != ' ' && *endptr != '\t' && *endptr != 0))
                    return false;
                line = endptr;
                EATWS();
                color_y = Slic3r::strtod_decimal_point(line, &endptr);
                if (endptr == 0 || (*endptr != ' ' && *endptr != '\t' && *endptr != 0))
                     return false;
                line = endptr;
                EATWS();
                color_z = Slic3r::strtod_decimal_point(line, &endptr);
                if (endptr == 0 || (*endptr != ' ' && *endptr != '\t' && *endptr != 0))
                    return false;
                line = endptr;
                EATWS();
                color_w = 1.0;//default define alpha = 1.0
                if (*line != 0) {
                    color_w = Slic3r::strtod_decimal_point(line, &endptr);
                    if (endptr == 0 || (*endptr != ' ' && *endptr != '\t' && *endptr != 0)) return false;
                    line = endptr;
                    EATWS();
                }
			}
            // the following check is commented out because there may be obj files containing extra data, as those generated by Meshlab,
            // see https://dev.prusa3d.com/browse/SPE-1019 for an example,
            // and this would lead to a crash because no vertex would be stored
//            if (*line != 0)
//                return false;
            data.coordinates.push_back((float)x);
			data.coordinates.push_back((float)y);
			data.coordinates.push_back((float)z);
            data.coordinates.push_back((float) color_x);
            data.coordinates.push_back((float) color_y);
            data.coordinates.push_back((float) color_z);
            data.coordinates.push_back((float) color_w);
			break;
		}
		}
		break;
	}
	case 'f':
	{
		// face
		EATWS();
		if (*line == 0)
			return false;

		// current vertex to be parsed
		ObjVertex vertex;
		char *endptr = 0;
		while (*line != 0) {
			// Parse a single vertex reference.
			vertex.coordIdx			= 0;
			vertex.normalIdx		= 0;
			vertex.textureCoordIdx	= 0;
			vertex.coordIdx = strtol(line, &endptr, 10);
			// Coordinate has to be defined
			if (endptr == 0 || (*endptr != ' ' && *endptr != '\t' && *endptr != '/' && *endptr != 0))
				return false;
			line = endptr;
			if (*line == '/') {
				++ line;
				// Texture coordinate index may be missing after a 1st slash, but then the normal index has to be present.
				if (*line != '/') {
					// Parse the texture coordinate index.
					vertex.textureCoordIdx = strtol(line, &endptr, 10);
					if (endptr == 0 || (*endptr != ' ' && *endptr != '\t' && *endptr != '/' && *endptr != 0))
						return false;
					line = endptr;
				}
				if (*line == '/') {
					// Parse normal index.
					++ line;
					vertex.normalIdx = strtol(line, &endptr, 10);
					if (endptr == 0 || (*endptr != ' ' && *endptr != '\t' && *endptr != 0))
						return false;
					line = endptr;
				}
			}
			if (vertex.coordIdx < 0)
                vertex.coordIdx += (int) data.coordinates.size() / OBJ_VERTEX_LENGTH;
            else
				-- vertex.coordIdx;
			if (vertex.normalIdx < 0)
                vertex.normalIdx += (int)data.normals.size() / 3;
            else
				-- vertex.normalIdx;
			if (vertex.textureCoordIdx < 0)
                vertex.textureCoordIdx += (int)data.textureCoordinates.size() / OBJ_TEXCOORD_LENGTH;
            else
				-- vertex.textureCoordIdx;
			data.vertices.push_back(vertex);
			EATWS();
		}
        if (data.usemtls.size() > 0) {
			data.usemtls.back().vertexIdxEnd = (int) data.vertices.size();
		}
        if (data.usemtls.size() > 0) {
            int face_index_count = 0;
            for (int i = data.vertices.size() - 1; i >= 0; i--) {
                if (data.vertices[i].coordIdx == -1) {
					break;
				}
                face_index_count++;
            }
            if (face_index_count >= 3) {
                data.usemtls.back().face_end += face_index_count - 2;
            }
        }
		vertex.coordIdx			= -1;
		vertex.normalIdx		= -1;
		vertex.textureCoordIdx	= -1;
		data.vertices.push_back(vertex);
		break;
	}
	case 'm':
	{
		if (*(line ++) != 't' ||
			*(line ++) != 'l' ||
			*(line ++) != 'l' ||
			*(line ++) != 'i' ||
			*(line ++) != 'b')
			return false;
		// mtllib [external .mtl file name]
		// printf("mtllib %s\r\n", line);
		EATWS();
		data.mtllibs.push_back(std::string(line));
		break;
	}
	case 'u':
	{
		if (*(line ++) != 's' ||
			*(line ++) != 'e' ||
			*(line ++) != 'm' ||
			*(line ++) != 't' ||
			*(line ++) != 'l')
			return false;
		// usemtl [material name]
		// printf("usemtl %s\r\n", line);
		EATWS();
        if (data.usemtls.size()>0) {
			data.usemtls.back().vertexIdxEnd = (int) data.vertices.size();
		}
		ObjUseMtl usemtl;
        usemtl.vertexIdxFirst = (int)data.vertices.size();
        usemtl.name = line;
		data.usemtls.push_back(usemtl);
        if (data.usemtls.size() == 1) {
            data.usemtls.back().face_start = 0;
		}
		else {//>=2
            auto count       = data.usemtls.size();
            auto& last_usemtl = data.usemtls[count-1];
            auto& last_last_usemtl  = data.usemtls[count - 2];
            last_usemtl.face_start = last_last_usemtl.face_end + 1;
		}
        data.usemtls.back().face_end = data.usemtls.back().face_start - 1;
		break;
	}
	case 'o':
	{
		// o [object name]
		EATWS();
		while (*line != ' ' && *line != '\t' && *line != 0)
			++ line;
		// copy name to line.
		EATWS();
		if (*line != 0)
			return false;
		ObjObject object;
        object.vertexIdxFirst = (int)data.vertices.size();
        object.name = line;
		data.objects.push_back(object);
		break;
	}
	case 'g':
	{
		// g [group name]
		// printf("group %s\r\n", line);
		ObjGroup group;
        group.vertexIdxFirst = (int)data.vertices.size();
        group.name = line;
		data.groups.push_back(group);
		break;
	}
	case 's':
	{
		// s 1 / off
		char c2 = *line ++;
		if (c2 != ' ' && c2 != '\t')
			return false;
		EATWS();
		char *endptr = 0;
		long g = strtol(line, &endptr, 10);
		if (endptr == 0 || (*endptr != ' ' && *endptr != '\t' && *endptr != 0))
			return false;
		line = endptr;
		EATWS();
		if (*line != 0)
			return false;
		ObjSmoothingGroup group;
        group.vertexIdxFirst = (int)data.vertices.size();
        group.smoothingGroupID = g;
		data.smoothingGroups.push_back(group);
		break;
	}
	default:
    	BOOST_LOG_TRIVIAL(error) << "ObjParser: Unknown command: " << c1;
		break;
	}

	return true;
}
static std::string cur_mtl_name = "";
static bool mtl_is_space(char c)
{
    return c == ' ' || c == '\t' || c == '\r';
}

static const char* mtl_skip_ws(const char *line)
{
    while (mtl_is_space(*line))
        ++line;
    return line;
}

static const char* mtl_skip_token(const char *line)
{
    while (*line != 0 && !mtl_is_space(*line))
        ++line;
    return line;
}

static bool mtl_token_equals(const char *begin, const char *end, const char *token)
{
    const size_t len = static_cast<size_t>(end - begin);
    return strlen(token) == len && strncmp(begin, token, len) == 0;
}

static std::string mtl_trim_value(const char *line)
{
    const char *begin = mtl_skip_ws(line);
    const char *end   = begin + strlen(begin);
    while (end > begin && mtl_is_space(*(end - 1)))
        --end;
    return std::string(begin, end);
}

static bool mtl_skip_numeric_token(const char *&line)
{
    const char *begin = mtl_skip_ws(line);
    if (*begin == 0)
        return false;
    char *endptr = 0;
    Slic3r::strtod_decimal_point(begin, &endptr);
    if (endptr == begin || (!mtl_is_space(*endptr) && *endptr != 0))
        return false;
    line = mtl_skip_ws(endptr);
    return true;
}

static bool mtl_skip_required_tokens(const char *&line, int count)
{
    for (int i = 0; i < count; ++i) {
        line = mtl_skip_ws(line);
        if (*line == 0)
            return false;
        line = mtl_skip_token(line);
    }
    line = mtl_skip_ws(line);
    return true;
}

static std::string mtl_parse_texture_name(const char *line)
{
    const char *original = mtl_skip_ws(line);
    const char *current  = original;

    while (*current == '-') {
        const char *option_begin = current;
        const char *option_end   = mtl_skip_token(current);
        current = option_end;

        if (mtl_token_equals(option_begin, option_end, "-o") ||
            mtl_token_equals(option_begin, option_end, "-s") ||
            mtl_token_equals(option_begin, option_end, "-t")) {
            int skipped = 0;
            while (skipped < 3 && mtl_skip_numeric_token(current))
                ++skipped;
            if (skipped == 0)
                return mtl_trim_value(original);
            continue;
        }

        int option_args = -1;
        if (mtl_token_equals(option_begin, option_end, "-mm"))
            option_args = 2;
        else if (mtl_token_equals(option_begin, option_end, "-bm") ||
                 mtl_token_equals(option_begin, option_end, "-boost") ||
                 mtl_token_equals(option_begin, option_end, "-texres") ||
                 mtl_token_equals(option_begin, option_end, "-clamp") ||
                 mtl_token_equals(option_begin, option_end, "-blendu") ||
                 mtl_token_equals(option_begin, option_end, "-blendv") ||
                 mtl_token_equals(option_begin, option_end, "-cc") ||
                 mtl_token_equals(option_begin, option_end, "-imfchan") ||
                 mtl_token_equals(option_begin, option_end, "-type"))
            option_args = 1;

        if (option_args < 0 || !mtl_skip_required_tokens(current, option_args))
            return mtl_trim_value(original);
    }

    return mtl_trim_value(current);
}

static bool        mtl_parseline(const char *line, MtlData &data)
{
    if (*line == 0) return true;
    assert(Slic3r::is_decimal_separator_point());
    // Ignore whitespaces at the beginning of the line.
    // FIXME is this a good idea?
    EATWS();

    char c1 = *line++;
    switch (c1) {
        case '#': {// Comment, ignore the rest of the line.
            break;
        }
		case 'n': {
			if (*(line++) != 'e' || *(line++) != 'w' || *(line++) != 'm' || *(line++) != 't' || *(line++) != 'l')
				return false;
			EATWS();
			ObjNewMtl new_mtl;
            cur_mtl_name = line;
            data.new_mtl_unmap[cur_mtl_name] = std::make_shared<ObjNewMtl>();
            data.mtl_orders.emplace_back(cur_mtl_name);
			break;
		}
        case 'm': {
            if (*(line++) != 'a' || *(line++) != 'p' || *(line++) != '_' || *(line++) != 'K' || *(line++) != 'd') return false;
            EATWS();
            if (data.new_mtl_unmap.find(cur_mtl_name) != data.new_mtl_unmap.end()) {
				data.new_mtl_unmap[cur_mtl_name]->map_Kd = mtl_parse_texture_name(line);
			}
            break;
        }
        case 'N': {
            char cur_char = *(line++);
            if (cur_char == 's') {
                EATWS();
                char * endptr = 0;
                double ns     = Slic3r::strtod_decimal_point(line, &endptr);
                if (data.new_mtl_unmap.find(cur_mtl_name) != data.new_mtl_unmap.end()) {
					data.new_mtl_unmap[cur_mtl_name]->Ns = (float) ns;
				}
            } else if (cur_char == 'i') {
                EATWS();
                char * endptr = 0;
                double ni    = Slic3r::strtod_decimal_point(line, &endptr);
                if (data.new_mtl_unmap.find(cur_mtl_name) != data.new_mtl_unmap.end()) {
					data.new_mtl_unmap[cur_mtl_name]->Ni = (float) ni;
				}
            }
            break;
        }
        case 'K': {
            char cur_char = *(line++);
            if (cur_char == 'a') {
                EATWS();
                char * endptr = 0;
                double x      = Slic3r::strtod_decimal_point(line, &endptr);
                if (endptr == 0 || (*endptr != ' ' && *endptr != '\t')) return false;
                line = endptr;
                EATWS();
                double y = Slic3r::strtod_decimal_point(line, &endptr);
                if (endptr == 0 || (*endptr != ' ' && *endptr != '\t')) return false;
                line = endptr;
                EATWS();
                double z = Slic3r::strtod_decimal_point(line, &endptr);
                if (endptr == 0 || (*endptr != ' ' && *endptr != '\t' && *endptr != 0)) return false;
                line = endptr;
                EATWS();
                if (data.new_mtl_unmap.find(cur_mtl_name) != data.new_mtl_unmap.end()) {
                    data.new_mtl_unmap[cur_mtl_name]->Ka[0] = x;
                    data.new_mtl_unmap[cur_mtl_name]->Ka[1] = y;
                    data.new_mtl_unmap[cur_mtl_name]->Ka[2] = z;
                }
            } else if (cur_char == 'd') {
                EATWS();
                char * endptr = 0;
                double x      = Slic3r::strtod_decimal_point(line, &endptr);
                if (endptr == 0 || (*endptr != ' ' && *endptr != '\t')) return false;
                line = endptr;
                EATWS();
                double y = Slic3r::strtod_decimal_point(line, &endptr);
                if (endptr == 0 || (*endptr != ' ' && *endptr != '\t')) return false;
                line = endptr;
                EATWS();
                double z = Slic3r::strtod_decimal_point(line, &endptr);
                if (endptr == 0 || (*endptr != ' ' && *endptr != '\t' && *endptr != 0)) return false;
                line = endptr;
                EATWS();
                if (data.new_mtl_unmap.find(cur_mtl_name) != data.new_mtl_unmap.end()) {
                    data.new_mtl_unmap[cur_mtl_name]->Kd[0] = x;
                    data.new_mtl_unmap[cur_mtl_name]->Kd[1] = y;
                    data.new_mtl_unmap[cur_mtl_name]->Kd[2] = z;
                }
            } else if (cur_char == 's') {
                EATWS();
                char * endptr = 0;
                double x      = Slic3r::strtod_decimal_point(line, &endptr);
                if (endptr == 0 || (*endptr != ' ' && *endptr != '\t')) return false;
                line = endptr;
                EATWS();
                double y = Slic3r::strtod_decimal_point(line, &endptr);
                if (endptr == 0 || (*endptr != ' ' && *endptr != '\t')) return false;
                line = endptr;
                EATWS();
                double z = Slic3r::strtod_decimal_point(line, &endptr);
                if (endptr == 0 || (*endptr != ' ' && *endptr != '\t' && *endptr != 0)) return false;
                line = endptr;
                EATWS();
                if (data.new_mtl_unmap.find(cur_mtl_name) != data.new_mtl_unmap.end()) {
                    data.new_mtl_unmap[cur_mtl_name]->Ks[0] = x;
                    data.new_mtl_unmap[cur_mtl_name]->Ks[1] = y;
                    data.new_mtl_unmap[cur_mtl_name]->Ks[2] = z;
                }
            } else if (cur_char == 'e') {
                EATWS();
                char * endptr = 0;
                double x      = Slic3r::strtod_decimal_point(line, &endptr);
                if (endptr == 0 || (*endptr != ' ' && *endptr != '\t')) return false;
                line = endptr;
                EATWS();
                double y = Slic3r::strtod_decimal_point(line, &endptr);
                if (endptr == 0 || (*endptr != ' ' && *endptr != '\t')) return false;
                line = endptr;
                EATWS();
                double z = Slic3r::strtod_decimal_point(line, &endptr);
                if (endptr == 0 || (*endptr != ' ' && *endptr != '\t' && *endptr != 0)) return false;
                line = endptr;
                EATWS();
                if (data.new_mtl_unmap.find(cur_mtl_name) != data.new_mtl_unmap.end()) {
                    data.new_mtl_unmap[cur_mtl_name]->Ke[0] = x;
                    data.new_mtl_unmap[cur_mtl_name]->Ke[1] = y;
                    data.new_mtl_unmap[cur_mtl_name]->Ke[2] = z;
                }
            }
            break;
        }
        case 'i': {
            if (*(line++) != 'l' || *(line++) != 'l' || *(line++) != 'u' || *(line++) != 'm')
				return false;
            EATWS();
            char * endptr = 0;
            double illum  = Slic3r::strtod_decimal_point(line, &endptr);
            if (data.new_mtl_unmap.find(cur_mtl_name) != data.new_mtl_unmap.end()) {
				data.new_mtl_unmap[cur_mtl_name]->illum = (float) illum;
			}
            break;
        }
        case 'd': {
            EATWS();
            char * endptr = 0;
            double d  = Slic3r::strtod_decimal_point(line, &endptr);
            if (data.new_mtl_unmap.find(cur_mtl_name) != data.new_mtl_unmap.end()) {
				data.new_mtl_unmap[cur_mtl_name]->d = (float) d;
			}
            break;
        }
        case 'T': {
            char cur_char = *(line++);
            if (cur_char == 'r') {
                EATWS();
                char * endptr = 0;
                double tr     = Slic3r::strtod_decimal_point(line, &endptr);
                if (data.new_mtl_unmap.find(cur_mtl_name) != data.new_mtl_unmap.end()) {
                    data.new_mtl_unmap[cur_mtl_name]->Tr = (float) tr;
                }
                break;
            } else if (cur_char == 'f') {
                EATWS();
                char * endptr = 0;
                double x      = Slic3r::strtod_decimal_point(line, &endptr);
                if (endptr == 0 || (*endptr != ' ' && *endptr != '\t')) return false;
                line = endptr;
                EATWS();
                double y = Slic3r::strtod_decimal_point(line, &endptr);
                if (endptr == 0 || (*endptr != ' ' && *endptr != '\t')) return false;
                line = endptr;
                EATWS();
                double z = Slic3r::strtod_decimal_point(line, &endptr);
                if (endptr == 0 || (*endptr != ' ' && *endptr != '\t' && *endptr != 0)) return false;
                line = endptr;
                EATWS();
                if (data.new_mtl_unmap.find(cur_mtl_name) != data.new_mtl_unmap.end()) {
                    data.new_mtl_unmap[cur_mtl_name]->Tf[0] = x;
                    data.new_mtl_unmap[cur_mtl_name]->Tf[1] = y;
                    data.new_mtl_unmap[cur_mtl_name]->Tf[2] = z;
                }
                break;
            }
        }
    }
    return true;
}

bool objparse(const char *path, ObjData &data)
{
    Slic3r::CNumericLocalesSetter locales_setter;

	FILE *pFile = boost::nowide::fopen(path, "rt");
	if (pFile == 0)
		return false;

	try {
		char buf[65536 * 2];
		size_t len = 0;
		size_t lenPrev = 0;
		while ((len = ::fread(buf + lenPrev, 1, 65536, pFile)) != 0) {
			len += lenPrev;
			size_t lastLine = 0;
			for (size_t i = 0; i < len; ++ i)
				if (buf[i] == '\r' || buf[i] == '\n') {
					buf[i] = 0;
					char *c = buf + lastLine;
					while (*c == ' ' || *c == '\t')
						++ c;
					//FIXME check the return value and exit on error?
					// Will it break parsing of some obj files?
					obj_parseline(c, data);
					lastLine = i + 1;
				}
			lenPrev = len - lastLine;
			if (lenPrev > 65536) {
		    	BOOST_LOG_TRIVIAL(error) << "ObjParser: Excessive line length";
				::fclose(pFile);
				return false;
			}
			memmove(buf, buf + lastLine, lenPrev);
		}
    }
    catch (std::bad_alloc&) {
    	BOOST_LOG_TRIVIAL(error) << "ObjParser: Out of memory";
	}
	::fclose(pFile);
	return true;
}

bool mtlparse(const char *path, MtlData &data)
{
    Slic3r::CNumericLocalesSetter locales_setter;

    FILE *pFile = boost::nowide::fopen(path, "rt");
    if (pFile == 0) return false;
    cur_mtl_name = "";
    try {
        char   buf[65536 * 2];
        size_t len     = 0;
        size_t lenPrev = 0;
        while ((len = ::fread(buf + lenPrev, 1, 65536, pFile)) != 0) {
            len += lenPrev;
            size_t lastLine = 0;
            for (size_t i = 0; i < len; ++i)
                if (buf[i] == '\r' || buf[i] == '\n') {
                    buf[i]  = 0;
                    char *c = buf + lastLine;
                    while (*c == ' ' || *c == '\t') ++c;
                    // FIXME check the return value and exit on error?
                    // Will it break parsing of some obj files?
                    mtl_parseline(c, data);
                    lastLine = i + 1;
                }
            lenPrev = len - lastLine;
            if (lenPrev > 65536) {
                BOOST_LOG_TRIVIAL(error) << "MtlParser: Excessive line length";
                ::fclose(pFile);
                return false;
            }
            memmove(buf, buf + lastLine, lenPrev);
        }
    } catch (std::bad_alloc &) {
        BOOST_LOG_TRIVIAL(error) << "MtlParser: Out of memory";
    }
    ::fclose(pFile);
    return true;
}

bool objparse(std::istream &stream, ObjData &data)
{
    Slic3r::CNumericLocalesSetter locales_setter;

    try {
        char buf[65536 * 2];
        size_t len = 0;
        size_t lenPrev = 0;
        while ((len = size_t(stream.read(buf + lenPrev, 65536).gcount())) != 0) {
            len += lenPrev;
            size_t lastLine = 0;
            for (size_t i = 0; i < len; ++ i)
                if (buf[i] == '\r' || buf[i] == '\n') {
                    buf[i] = 0;
                    char *c = buf + lastLine;
                    while (*c == ' ' || *c == '\t')
                        ++ c;
                    obj_parseline(c, data);
                    lastLine = i + 1;
                }
            lenPrev = len - lastLine;
            memmove(buf, buf + lastLine, lenPrev);
        }
    }
    catch (std::bad_alloc&) {
    	BOOST_LOG_TRIVIAL(error) << "ObjParser: Out of memory";
    	return false;
    }
    
    return true;
}

template<typename T> 
bool savevector(FILE *pFile, const std::vector<T> &v)
{
	size_t cnt = v.size();
	::fwrite(&cnt, 1, sizeof(cnt), pFile);
	//FIXME sizeof(T) works for data types leaving no gaps in the allocated vector because of alignment of the T type.
	if (! v.empty())
		::fwrite(&v.front(), 1, sizeof(T) * cnt, pFile);
	return true;
}

bool savevector(FILE *pFile, const std::vector<std::string> &v)
{
	size_t cnt = v.size();
	::fwrite(&cnt, 1, sizeof(cnt), pFile);
	for (size_t i = 0; i < cnt; ++ i) {
		size_t len = v[i].size();
		::fwrite(&len, 1, sizeof(cnt), pFile);
		::fwrite(v[i].c_str(), 1, len, pFile);
	}
	return true;
}

template<typename T>
bool savevectornameidx(FILE *pFile, const std::vector<T> &v)
{
	size_t cnt = v.size();
	::fwrite(&cnt, 1, sizeof(cnt), pFile);
	for (size_t i = 0; i < cnt; ++ i) {
		::fwrite(&v[i].vertexIdxFirst, 1, sizeof(int), pFile);
		size_t len = v[i].name.size();
		::fwrite(&len, 1, sizeof(cnt), pFile);
		::fwrite(v[i].name.c_str(), 1, len, pFile);
	}
	return true;
}

// Size of an open file, measured once with 64-bit offsets so caches over 2 GiB are not misjudged on Windows.
static bool file_size(FILE *pFile, size_t &size)
{
#ifdef _WIN32
	if (::_fseeki64(pFile, 0, SEEK_END) != 0)
		return false;
	const int64_t end = ::_ftelli64(pFile);
	const bool rewound = ::_fseeki64(pFile, 0, SEEK_SET) == 0;
#else
	static_assert(sizeof(off_t) >= 8, "fseeko/ftello need 64-bit offsets to measure caches over 2 GiB");
	if (::fseeko(pFile, 0, SEEK_END) != 0)
		return false;
	const int64_t end = ::ftello(pFile);
	const bool rewound = ::fseeko(pFile, 0, SEEK_SET) == 0;
#endif
	if (end < 0 || !rewound)
		return false;
	size = static_cast<uint64_t>(end) > std::numeric_limits<size_t>::max() ? std::numeric_limits<size_t>::max() : static_cast<size_t>(end);
	return true;
}

// Reads exactly len bytes and charges them to the bytes left in the file, so every count can be bounded
// by that budget before anything is allocated.
static bool read_bytes(FILE *pFile, void *dst, size_t len, size_t &remaining)
{
	if (len > remaining || ::fread(dst, 1, len, pFile) != len)
		return false;
	remaining -= len;
	return true;
}

template<typename T> 
bool loadvector(FILE *pFile, std::vector<T> &v, size_t &remaining)
{
	v.clear();
	size_t cnt = 0;
	if (!read_bytes(pFile, &cnt, sizeof(cnt), remaining) || cnt > remaining / sizeof(T))
		return false;
	//FIXME sizeof(T) works for data types leaving no gaps in the allocated vector because of alignment of the T type.
	if (cnt != 0) {
		v.assign(cnt, T());
		if (!read_bytes(pFile, v.data(), cnt * sizeof(T), remaining))
			return false;
	}
	return true;
}

bool loadvector(FILE *pFile, std::vector<std::string> &v, size_t &remaining)
{
	v.clear();
	size_t cnt = 0;
	// Each string takes at least its length field.
	if (!read_bytes(pFile, &cnt, sizeof(cnt), remaining) || cnt > remaining / sizeof(size_t))
		return false;
	// Records are appended as they are read, so memory grows only with data actually present.
	for (size_t i = 0; i < cnt; ++ i) {
		size_t len = 0;
		if (!read_bytes(pFile, &len, sizeof(len), remaining) || len > remaining)
			return false;
		std::string s(len, '\0');
		if (!read_bytes(pFile, s.data(), len, remaining))
			return false;
		v.push_back(std::move(s));
	}
	return true;
}

template<typename T>
bool loadvectornameidx(FILE *pFile, std::vector<T> &v, size_t &remaining)
{
	v.clear();
	size_t cnt = 0;
	// Each record takes at least its vertex index and name length.
	if (!read_bytes(pFile, &cnt, sizeof(cnt), remaining) || cnt > remaining / (sizeof(int) + sizeof(size_t)))
		return false;
	for (size_t i = 0; i < cnt; ++ i) {
		T record{};
		size_t len = 0;
		if (!read_bytes(pFile, &record.vertexIdxFirst, sizeof(int), remaining) ||
			!read_bytes(pFile, &len, sizeof(len), remaining) || len > remaining)
			return false;
		record.name.assign(len, ' ');
		if (!read_bytes(pFile, record.name.data(), len, remaining))
			return false;
		v.push_back(std::move(record));
	}
	return true;
}

bool objbinsave(const char *path, const ObjData &data)
{
	FILE *pFile = boost::nowide::fopen(path, "wb");
	if (pFile == 0)
		return false;

	size_t version = 1;
	::fwrite(&version, 1, sizeof(version), pFile);

	bool result =
		savevector(pFile, data.coordinates)			&&
		savevector(pFile, data.textureCoordinates)	&&
		savevector(pFile, data.normals)				&&
		savevector(pFile, data.parameters)			&&
		savevector(pFile, data.mtllibs)				&&
		savevectornameidx(pFile, data.usemtls)		&&
		savevectornameidx(pFile, data.objects)		&&
		savevectornameidx(pFile, data.groups)		&&
		savevector(pFile, data.smoothingGroups)		&&
		savevector(pFile, data.vertices);

	::fclose(pFile);
	return result;
}

bool objbinload(const char *path, ObjData &data)
{
	std::unique_ptr<FILE, decltype(&::fclose)> file(boost::nowide::fopen(path, "rb"), &::fclose);
	FILE *pFile = file.get();
	size_t remaining = 0;
	if (pFile == 0 || !file_size(pFile, remaining))
		return false;

	// objbinsave writes the version as size_t, so read it back with the same width.
	data.version = 0;
	size_t serialized_version = 0;
	if (!read_bytes(pFile, &serialized_version, sizeof(serialized_version), remaining) || serialized_version != 1)
		return false;
	data.version = 1;

	return
		loadvector(pFile, data.coordinates, remaining)			&&
		loadvector(pFile, data.textureCoordinates, remaining)	&&
		loadvector(pFile, data.normals, remaining)				&&
		loadvector(pFile, data.parameters, remaining)			&&
		loadvector(pFile, data.mtllibs, remaining)				&&
		loadvectornameidx(pFile, data.usemtls, remaining)		&&
		loadvectornameidx(pFile, data.objects, remaining)		&&
		loadvectornameidx(pFile, data.groups, remaining)		&&
		loadvector(pFile, data.smoothingGroups, remaining)		&&
		loadvector(pFile, data.vertices, remaining);
}

template<typename T>
bool vectorequal(const std::vector<T> &v1, const std::vector<T> &v2)
{
	if (v1.size() != v2.size())
		return false;
	for (size_t i = 0; i < v1.size(); ++ i)
		if (! (v1[i] == v2[i]))
			return false;
	return true;
}

bool vectorequal(const std::vector<std::string> &v1, const std::vector<std::string> &v2)
{
	if (v1.size() != v2.size())
		return false;
	for (size_t i = 0; i < v1.size(); ++ i)
		if (v1[i].compare(v2[i]) != 0)
			return false;
	return true;
}

extern bool objequal(const ObjData &data1, const ObjData &data2)
{
	//FIXME ignore version number
	// version;

	return 
		vectorequal(data1.coordinates,			data2.coordinates)			&&
		vectorequal(data1.textureCoordinates,	data2.textureCoordinates)	&&
		vectorequal(data1.normals,				data2.normals)				&&
		vectorequal(data1.parameters,			data2.parameters)			&&
		vectorequal(data1.mtllibs,				data2.mtllibs)				&&
		vectorequal(data1.usemtls,				data2.usemtls)				&&
		vectorequal(data1.objects,				data2.objects)				&&
		vectorequal(data1.groups,				data2.groups)				&&
		vectorequal(data1.vertices,				data2.vertices);
}

} // namespace ObjParser
