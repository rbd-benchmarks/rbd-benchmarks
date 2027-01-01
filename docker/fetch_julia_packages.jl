# Fetch the packages pinned in Julia manifests with plain `git clone`, and place
# them where Julia 1.1's package manager looks for them.
# Usage: julia fetch_julia_packages.jl <general registry> <depot> <Manifest.toml>...
import Pkg
const registry, depot = ARGS[1], ARGS[2]
const regtoml = Pkg.TOML.parsefile(joinpath(registry, "Registry.toml"))
const newreg = joinpath(depot, "registries", "General")

function fetch(manifest)
    for (name, entries) in Pkg.TOML.parsefile(manifest), e in entries
        haskey(e, "git-tree-sha1") || continue
        uuid, tree = e["uuid"], e["git-tree-sha1"]
        slug = Base.version_slug(Base.UUID(uuid), Base.SHA1(tree))
        dest = joinpath(depot, "packages", name, slug)
        regpath = regtoml["packages"][uuid]["path"]
        if !isdir(joinpath(newreg, regpath))
            mkpath(dirname(joinpath(newreg, regpath)))
            cp(joinpath(registry, regpath), joinpath(newreg, regpath))
        end
        # Pkg.instantiate() insists that the registry lists every pinned version
        versions = joinpath(newreg, regpath, "Versions.toml")
        if haskey(e, "version") && !haskey(Pkg.TOML.parsefile(versions), e["version"])
            println("not in the registry, added locally: ", name, " ", e["version"])
            chmod(versions, 0o644)
            open(io -> println(io, "\n[\"", e["version"], "\"]\ngit-tree-sha1 = \"", tree, "\""), versions, "a")
        end
        isdir(dest) && continue
        url = get(e, "repo-url", Pkg.TOML.parsefile(joinpath(registry, regpath, "Package.toml"))["repo"])
        bare = joinpath("/tmp/clones", uuid)
        isdir(bare) || run(`git clone --quiet --bare $url $bare`)
        mkpath(dest)
        run(pipeline(`git --git-dir=$bare archive $tree`, `tar -x -C $dest`))
        println(name, " ", get(e, "version", "?"), " ", tree, " ", url)
    end
end

mkpath(newreg)
foreach(fetch, ARGS[3:end])
cp(joinpath(registry, "Registry.toml"), joinpath(newreg, "Registry.toml"), force=true)
