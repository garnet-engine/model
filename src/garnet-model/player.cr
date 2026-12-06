module Garnet::Model
  # Advances an instance's playhead from an explicit game or presentation clock.
  class Player
    getter asset : Asset
    getter clip : Clip?
    getter time : Time::Span = Time::Span.zero
    getter? looping = false
    @outgoing : Pose?
    @outgoing_clip : Clip?
    @outgoing_time = Time::Span.zero
    @outgoing_looping = false
    @fade_elapsed = Time::Span.zero
    @fade_duration = Time::Span.zero

    # Reports whether `#advance` is a no-op. Players start unpaused.
    getter? paused = false

    def initialize(@asset : Asset)
    end

    # Starts the asset clip named *name*. Raises `ArgumentError` if there is none.
    def play(name : String, *, loop : Bool = false, fade : Time::Span = Time::Span.zero, live_fade : Bool = false) : Nil
      clip = asset.clips.find { |candidate| candidate.name == name } || raise ArgumentError.new("No clip named #{name}")
      play(clip, loop: loop, fade: fade, live_fade: live_fade)
    end

    # Starts *clip* from zero. Plays once unless *loop* is true. With *fade*,
    # crossfades from the current pose over that duration. Set *live_fade* to
    # `true` to keep advancing the outgoing clip while fading out.
    def play(clip : Clip, *, loop : Bool = false, fade : Time::Span = Time::Span.zero, live_fade : Bool = false) : Nil
      raise ArgumentError.new("Clip fade cannot be negative") if fade < Time::Span.zero
      asset.validate_clip(clip)
      if fade > Time::Span.zero && live_fade && @clip && @outgoing.nil? && @outgoing_clip.nil?
        @outgoing = nil
        @outgoing_clip = @clip
        @outgoing_time = @time
        @outgoing_looping = @looping
      else
        @outgoing = fade > Time::Span.zero ? pose : nil
        @outgoing_clip = nil
      end
      @fade_duration = fade
      @fade_elapsed = Time::Span.zero
      @clip = clip
      @time = Time::Span.zero
      @looping = loop
    end

    # Holds the playhead and any fade.
    def pause : Nil
      @paused = true
    end

    # Lets `#advance` move the playhead again.
    def resume : Nil
      @paused = false
    end

    # Moves the playhead to *time*, wrapped for a looping clip and clamped otherwise.
    def seek(time : Time::Span) : Nil
      raise ArgumentError.new("Clip seek cannot be negative") if time < Time::Span.zero
      @time = place(time)
    end

    @[Deprecated("Pass the delta as a `Time::Span`.")]
    def advance(seconds : Float32) : Nil
      advance(seconds.to_f64.seconds)
    end

    # Moves the playhead and any fade by *delta* unless paused.
    def advance(delta : Time::Span) : Nil
      raise ArgumentError.new("Clip advancement cannot be negative") if delta < Time::Span.zero
      return if paused?

      @time = place(@time + delta) if clip

      if @outgoing || @outgoing_clip
        if out_clip = @outgoing_clip
          @outgoing_time = place_for(@outgoing_time + delta, out_clip, @outgoing_looping)
        end
        @fade_elapsed += delta
        if @fade_elapsed >= @fade_duration
          @outgoing = nil
          @outgoing_clip = nil
        end
      end
    end

    private def place(time : Time::Span) : Time::Span
      active = clip || return time
      place_for(time, active, looping?)
    end

    private def place_for(time : Time::Span, active : Clip, is_looping : Bool) : Time::Span
      if is_looping && active.duration > Time::Span.zero
        (time.total_nanoseconds.to_i128 % active.duration.total_nanoseconds.to_i128).nanoseconds
      else
        {time, active.duration}.min
      end
    end

    # Reports whether a non-looping clip reached its end and any fade completed.
    def finished? : Bool
      if active = clip
        !looping? && @time >= active.duration && @outgoing.nil? && @outgoing_clip.nil?
      else
        false
      end
    end

    # Samples the current pose, blending an outgoing fade.
    def pose : Pose
      current = asset.pose(@time, clip: clip)
      if out_clip = @outgoing_clip
        outgoing = asset.pose(@outgoing_time, clip: out_clip)
        outgoing.blend(current, (@fade_elapsed / @fade_duration).to_f32)
      elsif outgoing = @outgoing
        outgoing.blend(current, (@fade_elapsed / @fade_duration).to_f32)
      else
        current
      end
    end
  end
end
