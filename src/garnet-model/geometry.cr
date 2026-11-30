module Garnet::Model
  # A code-authored asset can place the very same mesh stream many times.
  class Builder
    @nodes = [] of Node

    def group(transform : M::Mat4 | M::Transform3D = M::Mat4.identity, *, parent : Int32? = nil, name : String? = nil) : Int32
      append(Node.new(name, parent, transform: transform))
    end

    def place(mesh : G::Mesh3D, material : G::Material3D = G::Material3D.new,
              *, transform : M::Mat4 | M::Transform3D = M::Mat4.identity, parent : Int32? = nil, name : String? = nil) : Int32
      append(Node.new(name, parent, [Primitive.new(mesh, material, name)], transform: transform))
    end

    def finish : Asset
      Asset.new(@nodes)
    end

    private def append(node : Node) : Int32
      index = @nodes.size
      if (parent = node.parent) && !(0 <= parent < index)
        raise ArgumentError.new("Mesh placement parent must already exist")
      end
      @nodes << node
      index
    end
  end

  module Geometry
    alias V = M::Vec3

    # A centered unit cube with independent UVs and a flat normal per face.
    def self.box : G::Mesh3D
      vertices = [
        {-0.5_f32, -0.5_f32, 0.5_f32}, {0.5_f32, -0.5_f32, 0.5_f32}, {0.5_f32, 0.5_f32, 0.5_f32}, {-0.5_f32, 0.5_f32, 0.5_f32},
        {0.5_f32, -0.5_f32, -0.5_f32}, {-0.5_f32, -0.5_f32, -0.5_f32}, {-0.5_f32, 0.5_f32, -0.5_f32}, {0.5_f32, 0.5_f32, -0.5_f32},
      ]
      positions = [] of Float32
      normals = [] of Float32
      uv = [] of Float32
      indices = [] of UInt32
      faces = [
        { {0, 1, 2, 3}, {0_f32, 0_f32, 1_f32} }, { {4, 5, 6, 7}, {0_f32, 0_f32, -1_f32} },
        { {1, 4, 7, 2}, {1_f32, 0_f32, 0_f32} }, { {5, 0, 3, 6}, {-1_f32, 0_f32, 0_f32} },
        { {3, 2, 7, 6}, {0_f32, 1_f32, 0_f32} }, { {5, 4, 1, 0}, {0_f32, -1_f32, 0_f32} },
      ]
      faces.each_with_index do |(face, normal), index|
        face.each { |corner| positions.concat(vertices[corner]); normals.concat(normal) }
        uv.concat([0_f32, 1_f32, 1_f32, 1_f32, 1_f32, 0_f32, 0_f32, 0_f32])
        start = (index * 4).to_u32
        indices.concat([start, start + 1, start + 2, start, start + 2, start + 3])
      end
      G::Mesh3D.new(G::Stream(Float32).new(positions), G::Stream(UInt32).new(indices),
        uvs: G::Stream(Float32).new(uv), normals: G::Stream(Float32).new(normals))
    end

    def self.loft(rings : Indexable(Array(V)), *, closed = true, caps = false) : G::Mesh3D
      sides = rings.first?.try(&.size) || 0
      if rings.size < 2 || sides < (closed ? 3 : 2) || rings.any? { |ring| ring.size != sides }
        raise ArgumentError.new("A loft requires at least two rings of equal width")
      end
      raise ArgumentError.new("An open loft cannot be capped") if caps && !closed
      stride = sides + (closed ? 1 : 0)
      positions = [] of Float32
      uv = [] of Float32
      indices = [] of UInt32
      rings.each_with_index do |ring, row|
        stride.times do |column|
          append(positions, ring[column % sides])
          uv << column.to_f32 / (stride - 1) << row.to_f32 / (rings.size - 1)
        end
      end
      (rings.size - 1).times do |row|
        (stride - 1).times do |column|
          near = (row * stride + column).to_u32
          far = near + stride.to_u32
          indices.concat([near, near + 1, far, far, near + 1, far + 1])
        end
      end
      if caps
        cap(rings.first, positions, uv, indices, true)
        cap(rings.last, positions, uv, indices, false)
      end
      G::Mesh3D.new(G::Stream(Float32).new(positions), G::Stream(UInt32).new(indices), uvs: G::Stream(Float32).new(uv))
    end

    def self.tube(path : Indexable(V), radius : Float32, *, sides = 16, caps = false) : G::Mesh3D
      unless radius.finite? && radius > 0 && sides >= 3
        raise ArgumentError.new("Expected a positive tube radius and at least three sides")
      end
      profile = Array(M::Vec2).new(sides) do |i|
        angle = i.to_f32 * (2_f32 * ::Math::PI.to_f32 / sides)
        M::Vec2.new(radius * ::Math.cos(angle), radius * ::Math.sin(angle))
      end
      extrude(profile, path, caps: caps)
    end

    def self.extrude(profile : Indexable(M::Vec2), path : Indexable(V), *, closed = true, caps = false) : G::Mesh3D
      raise ArgumentError.new("A sweep requires at least two path points") unless path.size >= 2
      segments = Array(V).new(path.size - 1) { |i| (path[i + 1] - path[i]).normalized }
      tangent = segments.first
      reference = {V.new(1_f32, 0_f32, 0_f32), V.new(0_f32, 1_f32, 0_f32), V.new(0_f32, 0_f32, 1_f32)}
        .min_by { |axis| axis.dot(tangent).abs }
      across = reference.cross(tangent).normalized
      rings = path.map_with_index do |point, i|
        next_tangent = if i == 0
                         segments.first
                       elsif i == path.size - 1
                         segments.last
                       else
                         (segments[i - 1] + segments[i]).normalized
                       end
        across = transport(across, tangent, next_tangent)
        tangent = next_tangent
        up = tangent.cross(across)
        profile.map { |vertex| point + across * vertex.x + up * vertex.y }
      end
      loft(rings, closed: closed, caps: caps)
    end

    # Profile coordinates are radius and height around the Y axis.
    def self.revolve(profile : Indexable(M::Vec2), *, sides = 24) : G::Mesh3D
      unless sides >= 3 && profile.size >= 2 && profile.all? { |point| point.all?(&.finite?) && point.x >= 0 }
        raise ArgumentError.new("A revolution needs a finite radius/height profile and at least three sides")
      end
      rings = profile.map do |point|
        Array(V).new(sides) do |i|
          angle = i.to_f32 * (2_f32 * ::Math::PI.to_f32 / sides)
          V.new(point.x * ::Math.cos(angle), point.y, -point.x * ::Math.sin(angle))
        end
      end
      loft(rings)
    end

    private def self.transport(across : V, from : V, to : V) : V
      dot = from.dot(to).clamp(-1_f32, 1_f32)
      raise ArgumentError.new("A sweep cannot reverse direction at a single path vertex") if dot <= -0.99999_f32
      axis = from.cross(to)
      (across + axis.cross(across) + axis.cross(axis.cross(across)) * (1_f32 / (1_f32 + dot))).normalized
    end

    private def self.append(positions, vector)
      positions << vector.x << vector.y << vector.z
    end

    # Caps are a triangle fan for planar, convex end rings.
    private def self.cap(ring, positions, uv, indices, reverse)
      start = (positions.size // 3).to_u32
      center = ring.reduce(V.new) { |sum, point| sum + point } * (1_f32 / ring.size)
      append(positions, center)
      uv << 0.5_f32 << 0.5_f32
      ring.each_with_index do |point, slot|
        append(positions, point)
        theta = slot.to_f32 * (2_f32 * ::Math::PI.to_f32 / ring.size)
        uv << 0.5_f32 + 0.5_f32 * ::Math.cos(theta) << 0.5_f32 + 0.5_f32 * ::Math.sin(theta)
      end
      ring.size.times do |slot|
        a = start + 1 + slot.to_u32
        b = start + 1 + ((slot + 1) % ring.size).to_u32
        indices.concat(reverse ? [start, b, a] : [start, a, b])
      end
    end
  end
end
