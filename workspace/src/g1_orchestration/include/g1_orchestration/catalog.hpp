#ifndef G1_ORCHESTRATION__CATALOG_HPP_
#define G1_ORCHESTRATION__CATALOG_HPP_

/**
 * @file catalog.hpp
 * @brief The skills a mission may use, as `config/catalog.yaml` describes them.
 *
 * Each skill is a macro subtree in `trees/library`. The catalog holds what a planner needs to know
 * about it and the executor needs to check: arguments, authority, and the time it may take.
 */

#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace g1_orchestration
{

/// Authority names a skill may need. `base` is a name only; both arms are taken together.
inline constexpr const char* kBaseResource     = "base";
inline constexpr const char* kLeftArmResource  = "left_arm";
inline constexpr const char* kRightArmResource = "right_arm";

/**
 * @brief One argument of a skill, or one of its outputs.
 */
struct SkillArg
{
    std::string name;
    /// What a planner writes: "string", or "world_id" for an id from the world model (canopy),
    /// which the planner checks against the live world model.
    std::string type;
    /// How the executor checks a value beyond its type: "" (any text), "id", "phrase", "station",
    /// or "number" (a decimal from `min` to `max`). A world_id with "phrase" also takes plain
    /// words the world model searches for, such as red mug.
    std::string format;
    /// For a world_id, what it names: "object", "room", or "" for either.
    std::string names;
    std::string description;
    /// The only values allowed, or empty when any is.
    std::vector<std::string> allowed;
    /// Whether `allowed` comes from restrict(), what the robot can do where it is, rather than
    /// from the catalog: a value an earlier step found on the robot may then stand in for one.
    bool narrowed = false;
    /// Names where a planner may get the value instead of asking a model, such as
    /// "label(object_id)". The executor still requires the argument in the mission.
    std::string default_from;
    /// The value it usually has, such as 90 for a turn's degrees: a plan may use it without the
    /// operator having said it. Empty when only they can say.
    std::string usual;
    /// For a number, the least and the most it may be.
    double min = 0.0;
    double max = 0.0;
};

/**
 * @brief How a skill brings the base up to what it handles, for a planner to tell whether a hand
 *        will get to it.
 */
struct SkillApproach
{
    /// The farthest it moves the base, m.
    double m = 0.0;
    /// How near the base's centre gets to the edge of what the thing stands on, m.
    double edge_m = 0.0;
    /// The farthest ahead of the base's centre it leaves the thing, m.
    double to_m = 0.0;
    /// How far to a side of the robot's heading the thing may be when it starts, degrees.
    double ahead_deg = 0.0;
};

/**
 * @brief One skill: a macro subtree and what is known about running it.
 */
struct Skill
{
    std::string           name;
    std::string           description;
    std::vector<SkillArg> args;
    /// What it hands on: each a port of its macro that a later step can take as an argument.
    std::vector<SkillArg>    outputs;
    std::vector<std::string> preconditions;
    std::vector<std::string> effects;
    std::vector<std::string> resources;
    bool                     idempotent = false;
    /// "observe", "world_edit", "motion" or "manipulation".
    std::string risk;
    /// The macro's own Timeout, which is also the most this skill counts for in a worst case.
    double max_duration_s = 0.0;
    /// ID of the macro subtree that implements it.
    std::string macro;
    /// How it closes on what it handles; none for a skill that does not.
    std::optional<SkillApproach> approach;
    /// For a skill a planner taught: "draft" until a mission with it succeeds, then "kept";
    /// empty for the library's.
    std::string learned;
    /// For a learned skill: the operator's request it was taught for.
    std::string taught_for;
    /// For a learned skill: when it was last taught or kept, in seconds since 1970.
    double taught_s = 0.0;

    /// Whether running it needs the arms.
    [[nodiscard]] bool needsArms() const;
};

/**
 * @brief The set of skills, and the identity a planner caches them under.
 */
class Catalog
{
public:
    /**
     * @brief Reads and checks a catalog file.
     *
     * @param file Path of catalog.yaml.
     * @throws std::runtime_error When the file is unreadable or a skill is malformed.
     */
    static Catalog load(const std::filesystem::path& file);

    /**
     * @brief Parses and checks catalog text.
     *
     * @param yaml_text The contents of a catalog.yaml.
     * @throws std::runtime_error When a skill is malformed.
     */
    static Catalog parse(std::string_view yaml_text);

    /// First 12 hex digits of the SHA-256 of the catalog text, and of the palette once bound.
    [[nodiscard]] const std::string& version() const { return version_; }

    /**
     * @brief Makes the version cover the palette that is served beside the catalog.
     *
     * The palette lists every leaf's ports as well as the skills', so a change to either bumps the
     * version a planner caches the catalog under.
     *
     * @param palette_xml The `<TreeNodesModel>` document `GetCatalog` serves.
     * @param bodies The taught skills' macros, which the palette does not show: a skill taught
     *        again with a new body is a new catalog.
     */
    void bindPalette(std::string_view palette_xml, std::string_view bodies = {});

    /**
     * @brief Limits one argument to the values in `Skill.arg=a|b`: what the robot can do where it
     *        is, such as the only objects its detector knows. Call before bindPalette(), since the
     *        version covers the limit.
     *
     * @throws std::runtime_error For text of another shape, an unknown skill or argument.
     */
    void restrict(std::string_view choice);

    [[nodiscard]] const std::vector<Skill>& skills() const { return skills_; }

    /// The skill implemented by macro @p macro, or null.
    [[nodiscard]] const Skill* findByMacro(std::string_view macro) const;

    /**
     * @brief This catalog with @p extra skills after its own, such as the learned ones. The
     *        version covers them; bind the palette again afterwards.
     *
     * @throws std::runtime_error When a name or a macro of @p extra is taken.
     */
    [[nodiscard]] Catalog withSkills(const std::vector<Skill>& extra) const;

    /// The catalog as the JSON `GetCatalog` serves: `catalog_version` and `skills`.
    [[nodiscard]] std::string json() const;

private:
    /// SHA-256 of the catalog text, whole.
    std::string        text_sha256_;
    std::string        version_;
    std::vector<Skill> skills_;
};

/**
 * @brief What is wrong with an argument the catalog would refuse: its type, format or range.
 *
 * @return Nothing for a sound one.
 */
std::optional<std::string> argProblem(const SkillArg& arg);

}  // namespace g1_orchestration

#endif  // G1_ORCHESTRATION__CATALOG_HPP_
