module Garnet::Model
  class Channel
    # glTF-style in tangent, value, out tangent. Tangents are units per second.
    private class Cubic
      @times : Array(Time::Span)
      @data : Array(Float32)

      def initialize(times : Indexable(Time::Span), data : Indexable(Float32), @arity : Int32)
        @times = times.to_a.dup
        @data = data.to_a.dup
        if @times.empty? || @times.first < Time::Span.zero || @data.size.to_i64 != @times.size.to_i64 * @arity * 3 ||
           !@data.all?(&.finite?)
          raise ArgumentError.new("Invalid cubic animation keys or tangents")
        end
        @times.each_cons_pair do |first, second|
          raise ArgumentError.new("Cubic key times must increase") unless first < second
        end
      end

      def end_time : Time::Span
        @times.last
      end

      def sample(time : Time::Span) : Array(Float32)
        return @data[@arity, @arity] if time <= @times.first
        return @data[@data.size - 2 * @arity, @arity] if time >= @times.last
        right = @times.bsearch_index { |key| key > time }.not_nil!
        seconds = (@times[right] - @times[right - 1]).total_seconds
        u = (time - @times[right - 1]).total_seconds / seconds
        u2, u3 = u*u, u*u*u
        a, b = (right - 1) * @arity * 3, right * @arity * 3
        Array(Float32).new(@arity) do |i|
          ((2*u3 - 3*u2 + 1)*@data[a + @arity + i] + (u3 - 2*u2 + u)*seconds*@data[a + 2*@arity + i] +
            (-2*u3 + 3*u2)*@data[b + @arity + i] + (u3 - u2)*seconds*@data[b + i]).to_f32
        end
      end
    end

    private enum Property
      Translation
      Rotation
      Scale
      Weights
    end

    getter node : Int32, duration : Time::Span, morph_arity : Int32?

    private def initialize(@node, @property : Property,
                           @track : Animation::Track(M::Quaternion) | Animation::Track(M::Vec3) | Animation::Track(Array(Float32)) | Cubic,
                           @morph_arity = nil)
      @duration = @track.end_time
    end

    def self.translation(node : Int32, times : Indexable(Time::Span), values : Indexable(M::Vec3), step = false) : self
      new(node, Property::Translation, vectors(times, values, step))
    end

    def self.scale(node : Int32, times : Indexable(Time::Span), values : Indexable(M::Vec3), step = false) : self
      new(node, Property::Scale, vectors(times, values, step))
    end

    def self.rotation(node : Int32, times : Indexable(Time::Span), values : Indexable(M::Quaternion), step = false) : self
      track = Animation::Track(M::Quaternion).new(keys(times, values, step)) { |a, b, t| a.slerp(b, t.to_f32) }
      new(node, Property::Rotation, track)
    end

    def self.cubic_translation(node : Int32, times : Indexable(Time::Span), samples : Indexable(Float32)) : self
      new(node, Property::Translation, Cubic.new(times, samples, 3))
    end

    def self.cubic_scale(node : Int32, times : Indexable(Time::Span), samples : Indexable(Float32)) : self
      new(node, Property::Scale, Cubic.new(times, samples, 3))
    end

    def self.cubic_rotation(node : Int32, times : Indexable(Time::Span), samples : Indexable(Float32)) : self
      new(node, Property::Rotation, Cubic.new(times, samples, 4))
    end

    def self.weights(node : Int32, times : Indexable(Time::Span), samples : Indexable(Float32), arity : Int32,
                     *, step = false, cubic = false) : self
      unless arity > 0 && samples.size.to_i64 == times.size.to_i64 * arity * (cubic ? 3 : 1) && samples.all?(&.finite?)
        raise ArgumentError.new("Morph weights require matching keys and target count")
      end
      if cubic
        new(node, Property::Weights, Cubic.new(times, samples, arity), arity)
      else
        rows = samples.each_slice(arity).to_a
        track = Animation::Track(Array(Float32)).new(keys(times, rows, step)) do |from, to, amount|
          from.map_with_index { |value, i| value + (to[i] - value) * amount.to_f32 }
        end
        new(node, Property::Weights, track, arity)
      end
    end

    protected def self.for_node(channel : self, node : Int32) : self
      new(node, channel.@property, channel.@track, channel.@morph_arity)
    end

    protected def sample_weights(time : Time::Span) : Array(Float32)
      track = @track
      track.is_a?(Cubic) ? track.sample(time) : track.as(Animation::Track(Array(Float32))).sample(time)
    end

    protected def apply(rest : M::Transform3D, time : Time::Span) : M::Transform3D
      case @property
      in .translation?
        M::Transform3D.new(vector(time), rest.orientation, rest.scale)
      in .scale?
        M::Transform3D.new(rest.position, rest.orientation, vector(time))
      in .rotation?
        track = @track
        orientation = if track.is_a?(Cubic)
                        points = track.sample(time)
                        M::Quaternion.new(points[0], points[1], points[2], points[3])
                      else
                        track.as(Animation::Track(M::Quaternion)).sample(time)
                      end
        M::Transform3D.new(rest.position, orientation, rest.scale)
      in .weights?
        rest
      end
    end

    private def vector(time : Time::Span) : M::Vec3
      track = @track
      if track.is_a?(Cubic)
        values = track.sample(time)
        M::Vec3.new(values[0], values[1], values[2])
      else
        track.as(Animation::Track(M::Vec3)).sample(time)
      end
    end

    private def self.vectors(times, values, step)
      Animation::Track(M::Vec3).new(keys(times, values, step)) { |a, b, t| a + (b - a) * t.to_f32 }
    end

    private def self.keys(times : Indexable(Time::Span), values : Indexable(T), step : Bool) : Array(Animation::Keyframe(T)) forall T
      unless times.size == values.size && !times.empty?
        raise ArgumentError.new("Animation tracks require matching time and value counts")
      end
      easing = step ? Animation::Hold.instance : Animation::Linear.instance
      times.map_with_index { |time, index| Animation::Keyframe(T).new(time, values[index], easing) }
    end
  end

  class Clip
    getter name : String?, duration : Time::Span

    def initialize(@name, channels : Enumerable(Channel))
      @channels = channels.to_a.dup
      @duration = @channels.max_of?(&.duration) || Time::Span.zero
    end

    def channels : Indexable(Channel)
      @channels
    end
  end
end
